"""在 Isaac Sim 中顯示輸送帶中文指令、判色進度、分工與停帶操作。"""
import json
import time


class ConveyorPanel:
    def __init__(self, application):
        import omni.ui as ui
        self.application, self.session, self.last_update = application, application.session, 0.
        self.window = ui.Window("Conveyor Command Center", width=500, height=820, position_x=925, position_y=55)
        with self.window.frame:
            with ui.ScrollingFrame():
                with ui.VStack(spacing=6, style={"font_size": 15, "margin": 5, "color": 0xFFE6E6E6}):
                    ui.Label("THREE-ARM CONVEYOR SORTING", height=28, style={"font_size": 19})
                    ui.Label("Convey -> RGB inspection -> indexed pick -> confirmed placement", height=40, word_wrap=True)
                    self.instruction = ui.SimpleStringModel("請依目前的分揀規則啟動輸送帶，將本批方塊分揀到對應料箱。")
                    ui.Label("Chinese / English instruction", height=22)
                    ui.StringField(self.instruction, multiline=True, height=70)
                    ui.Button("Execute instruction", height=30, clicked_fn=self._submit)
                    with ui.HStack(height=28):
                        ui.Button("Pause conveyor", clicked_fn=lambda: self.session.request_control({"action": "pause"}))
                        ui.Button("Resume conveyor", clicked_fn=lambda: self.session.request_control({"action": "resume"}))
                    with ui.HStack(height=28):
                        ui.Button("Overview / RGB camera", clicked_fn=self._toggle_camera)
                        ui.Button("Reset this batch", clicked_fn=lambda: application.request_scene(1))
                    self.status = ui.Label("Camera warming up...", height=80, word_wrap=True)
                    self.counts = ui.Label("", height=50, word_wrap=True)
                    self.rules = ui.Label("", height=75, word_wrap=True)
                    self.arms = ui.Label("", height=80, word_wrap=True)
                    ids = list(self.session.state.snapshot()["arms"])
                    self.arm_ids = ids; self.arm_combo = ui.ComboBox(0, *ids, height=26)
                    with ui.HStack(height=28):
                        ui.Button("Fault after next placement", clicked_fn=lambda: self._fault("fault_after_place"))
                        ui.Button("Report selected arm fault", clicked_fn=lambda: self._fault("arm_fault"))
                    ui.Label("Last LLM plan", height=22)
                    self.plan = ui.SimpleStringModel("")
                    with ui.ScrollingFrame(height=180):
                        ui.StringField(self.plan, multiline=True, read_only=True)
                    ui.Label("Model motion is kinematic; contact forces are not simulated.", height=40, word_wrap=True)

    def _submit(self):
        self.session.submit(self.instruction.as_string)

    def _fault(self, action):
        index = self.arm_combo.model.get_item_value_model().as_int
        self.session.request_control({"action": action, "arm_id": self.arm_ids[index]})

    def _toggle_camera(self):
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        if viewport:
            rgb = "/World/Cameras/" + self.session.camera_id
            viewport.camera_path = self.session.builder.OVERVIEW if str(viewport.camera_path) == rgb else rgb

    def update(self):
        if time.monotonic() - self.last_update < .3:
            return
        self.last_update = time.monotonic()
        value = self.session.snapshot(); state = value["state"]
        self.status.text = value["status"]
        total = len(state["cubes"]); complete = sum(c["status"] == "PLACED" for c in state["cubes"].values())
        self.counts.text = f"Conveyor: {value['conveyor_state']}\nRGB observed: {value['observed_count']}/{total} | Placed: {complete}/{total}"
        self.rules.text = "\n".join(f"{r['color_id']} -> {r['arm_id']} -> {r['output_bin_id']}" for r in state["sorting_rules"].values())
        self.arms.text = "\n".join(f"{aid}: {a['status']} | waiting {sum(c['owner_arm_id']==aid and c['status']=='ASSIGNED' for c in state['cubes'].values())} | placed {sum(c['owner_arm_id']==aid and c['status']=='PLACED' for c in state['cubes'].values())}" for aid, a in state["arms"].items())
        self.plan.set_value(json.dumps(value["last_plan"] or value["last_result"], ensure_ascii=False, indent=2))

    def close(self):
        self.window.visible = False
