"""用 Isaac Sim 5.1 重播情境四，以相機逐幀記錄影像、當時的程式行號和運單狀態。"""
import argparse
import copy
import inspect
import json
import os
from pathlib import Path
import sys
import traceback

import scene_source as st
import replay_tools as api
from transport_route import run_route


def main():
    parser = argparse.ArgumentParser(description="Replay G1-R008 using Isaac Sim 5.1 python.bat.")
    parser.add_argument("--assets-root", type=Path, default=os.environ.get(
        "ISAAC_ASSETS_ROOT", "C:/isaacsim_assets/Assets/Isaac/5.1"),
        help="Asset directory containing the original robot and vehicle USD files.")
    parser.add_argument("--take", type=Path, default=Path("take"),
                        help="New output directory for frames and timing. Use the same path with compose.py.")
    args = parser.parse_args()
    if not __debug__:
        raise RuntimeError("Run without -O to keep the route assertions enabled.")
    assets = args.assets_root.resolve()
    target = args.take.resolve()
    if target.exists():
        raise FileExistsError(f"Use --take with a new directory to protect earlier captures: {target}")
    source = copy.deepcopy(st.SOURCE)
    # Let the recorded tool call set the threshold, with no preconfigured rule.
    source["config"]["parameters"].pop("pickup_departure")
    st.validate_assets(source["config"], assets)
    settings = dict(assets_root=assets, take=target, camera_resolution=[1280, 720],
                    agv_speed_m_s=0.65, joint_speed_rad_s=1.10, cargo_transfer_seconds=3.0)
    target.mkdir(parents=True)
    frames = target / "frames"
    frames.mkdir()
    sys.argv = [sys.argv[0], "--portable-root", str(target / "simdata"), "--/app/vulkan=false"]

    def trace(*args):
        print("S4",*args,flush=True)
        with (target/'capture.log').open('a',encoding="utf8") as log:print(*args,file=log)
    trace("Starting",settings['assets_root'])
    from isaacsim import SimulationApp
    app=SimulationApp({"headless":True,"create_new_stage":False,"anti_aliasing":2,
        "width":1120,"height":720,"multi_gpu":False,"renderer":"RaytracedLighting",
        "extra_args":["--/app/viewport/grid/enabled=false","--/app/asyncRendering=false",
        "--/app/runLoops/main/rateLimitEnabled=false","--/app/file/ignoreUnsavedOnExit=true",
        "--/rtx-transient/dlssg/enabled=false","--/rtx/rendermode=RaytracedLighting",
        "--/persistent/isaac/asset_root/default="+assets.as_posix()]})
    try:
        import numpy as np
        from PIL import Image
        from pxr import Gf
        import omni.replicator.core as rep
        from factory_session import load_scene
        trace("Loading USD and models")
        s = None

        async def start_scene():
            nonlocal s
            s = await load_scene(source, settings)

        app.run_coroutine(start_scene())
        if s is None:
            raise RuntimeError("Scene initialization failed")
        stage=s.stage
        W,H=1120,740
        camera_path="/World/Cameras/FilmCam"
        cam=s.builder.Display(stage).camera(camera_path,[0,-7.25,6.35],[0,-1.2,.2],[0,0,1],34,35)
        cam.GetVerticalApertureAttr().Set(35.*H/W)
        view=cam.GetPrim().GetAttribute("xformOp:transform")
        product=rep.create.render_product(camera_path,(W,H))
        rgb=rep.AnnotatorRegistry.get_annotator("rgb")
        rgb.attach([product])
        rep.orchestrator.set_capture_on_play(False)
        views={
            "wide":((-.42,-7.10,6.60),(-.3,-1.17,.17)),
            "scan":((.68,-1.70,2.18),(0,.08,.72)),
            "arm":((.39,-1.62,1.82),(.02,-.02,.71)),
            "dock":((2.02,-3.43,2.58),(.16,-.63,.57)),
            "unload":((.35,-3.63,2.16),(1.95,-1.09,.36))}
        class Sim:
            box=st.ALIASES['BIN_03']
            color=next(o['color'] for o in st.CONFIG['bins'] if o['id']==st.ALIASES['BIN_03'])
            agv=st.AGV
            f=st.factory
            i=0
            frame=-1
            angle=None
            dt=1/16
            prior=None
            command=''
            def station(self):
                return s.agv_motion.actual_station(self.agv)
            def set_view(self,a):
                if a==self.angle:return
                self.angle=a
                eye,look=views[a]
                view.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*look),Gf.Vec3d(0,0,1)).GetInverse())
                for _ in range(5):app.update()
                for _ in range(2):rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
            def save(self,key,hold=0.,phase=-1):
                self.frame+=1
                rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
                pixels=rgb.get_data()
                if pixels is None or pixels.size==0:raise RuntimeError('Empty render')
                if self.frame==0 and pixels[:,:,:3].std()<3:raise RuntimeError("Frame not ready")
                img=Image.fromarray(np.ascontiguousarray(pixels[:,:,:3]))
                img.save(frames/f'{self.frame:05}.jpg',quality=94,subsampling=0)
                status=s.state.data
                order=next(iter(status['waybills'].values()),{})
                load=self.f.get_bin_load(s.state,self.box)
                count=load["count"]
                if count!=self.prior:
                    trace('COUNT',count,self.frame)
                    self.prior=count
                frame=dict(n=self.frame,name=key,phase=phase,cube=self.command,duration=hold or self.dt,view=self.angle,
                    detected=sum(o["detected_color_id"] is not None for o in status["cubes"].values()),
                    count=count,order=order.get('id'),waybill=order.get('status','NONE'),bin_location=load['location_id'],
                    car=status['agvs'][self.agv]['status'],xyz=s.agv_motion.vehicles[self.agv].position().tolist(),
                    line=next(i.lineno for i in inspect.stack(context=0) if i.function=='run_route'))
                with (target/"timing.jsonl").open("a",encoding="utf8") as out:out.write(json.dumps(frame)+"\n")
                if self.frame%64==0:trace("FRAME",self.frame,key,frame["waybill"])
            def hold(self,key,sec):
                trace(key,self.frame)
                self.set_view({"ASSIGNED":"arm","WAYBILL_CREATED":"arm","LOADED":"dock",
                            "ARRIVED":"unload","DELIVERED":"unload"}.get(key,'wide'))
                self.save(key,sec)
            def observe(self):
                self.set_view('scan')
                s.frame=20
                for i in range(100):
                    s._observe()
                    if i<10:self.save('CAMERA_RGB',.28)
                    if s.camera_ready:break
                observed={k:v['detected_color_id'] for k,v in s.state.data['cubes'].items()}
                trace('RGB',observed)
                assert s.camera_ready and sum(x==self.color for x in observed.values())==3
                Image.fromarray(s.camera.get_rgba()).save(target/'camera.png')
                self.save('CAMERA_READY',1.4)
            def pick(self,task,arm,cid,number):
                self.command=cid
                self.execute(self.f.request_next_pick(s.state,arm,task['id'],cid),'PICK_PLACE')
                assert self.f.get_bin_load(s.state,self.box)["count"]==number
                self.save("PLACED",1.0)
                self.command=''
            def execute(self,cmd,key):
                trace('DISPATCH',key,self.command)
                self.set_view({'PICK_PLACE':'arm','LOAD_CARGO':'dock','UNLOAD_CARGO':'unload','AT_PICKUP':'dock'}.get(key,'wide'))
                controller=s.arm_motion if key=="PICK_PLACE" else s.agv_motion
                sent=s.bridge.dispatch_pending()
                if len(sent)!=1 or sent[0]['status']!='SENT' or not controller.active:
                    raise RuntimeError("Not dispatched: "+str(sent))
                turning=key in ('EMPTY_PICKUP','DELIVERY','RETURN')
                for n in range(800):
                    phase=s.arm_motion.phase if controller==s.arm_motion else -1
                    if turning:
                        a=controller.active
                        obj=controller.vehicles[self.agv]
                        p=a['points'][a["index"]]
                        delta=p-obj.position()
                        # Back out before turning onto the marked aisle.
                        if a['index']==1 and np.linalg.norm(delta)>.02:
                            goal=0 if delta[0]>0 else 180
                        else:goal=90
                        turn=(goal-obj.yaw()+180)%360-180
                        if abs(turn)>2:
                            start=obj.yaw()
                            for t in np.linspace(0,1,17)[1:]:
                                obj.set_yaw(start+turn*t*t*(3-2*t))
                                controller._follow_loaded()
                                self.save(key,phase=phase)
                    controller.step(self.dt)
                    if turning and controller.active:
                        obj.set_yaw(goal)
                        controller._follow_loaded()
                    self.save(key,phase=phase)
                    if controller.active is None:break
                else:raise TimeoutError(key)
                s._collect_events()
                trace('CONFIRMED',key,self.frame)
                self.save(key,.52)
        for _ in range(42):app.update()
        sim=Sim()
        sim.set_view('wide')
        for _ in range(8):rep.orchestrator.step(delta_time=0.0,pause_timeline=False)
        case = api.CASE
        assert case["id"]=="G1-R008"
        order=run_route(s,case,api,sim)
        s._collect_events()
        s.flush()
        assert order["delivered"] and sim.station()==st.HOME
        assert all(s.state.get("cubes",cid)["location_id"]==st.DESTINATION for cid in order["cube_ids"])
        assert len(st.factory.get_events(s.state,event_type="CARGO_DELIVERED"))==1
        (target/'done.json').write_text(json.dumps(order,indent=2),encoding='utf8')
        trace('SUCCESS',sim.frame,order["cube_ids"])
        rgb.detach([product.path]);product.destroy()
        s.close()
        trace('CLOSED')
    except BaseException:
        trace('FAILURE',traceback.format_exc())
        raise
    finally:app.close(wait_for_replicator=False)


if __name__ == "__main__":
    main()
