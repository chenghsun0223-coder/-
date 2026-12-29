"""以本次錄得的實際工具參數在情境四重播三顆裝箱、運輸與回站。"""
def run_route(scene, case, api, sim):
    state = scene.state
    # Replay G1-R008, including the bin query.
    calls = case["turns"]
    for step in calls:
        for tool in step["calls"]:
            result = api.invoke(
                state, tool["name"],
                tool["arguments"],
                instruction=case["instruction"])
            assert result == step["result"]
            sim.hold(tool["name"], 1.4)

    # Inspect the physical IDs behind aliases.
    box = sim.box
    agv = sim.agv
    rule = state.get("shipping_rules", box)
    origin = rule["origin_station_id"]
    count = rule["threshold"]
    assert count == 3
    sim.hold("ROUTE_CONFIRMED", 1.5)

    # Read the sorting camera before selection.
    sim.observe()
    arm = state.get("bins", box)["arm_id"]
    camera = scene.camera_id
    zone = scene.config["pick_zone"]["id"]

    # Send the empty AGV to the pickup point.
    f = api.factory
    drive = f.request_vehicle_move(
        state, agv, origin)
    sim.execute(drive, "EMPTY_PICKUP")
    assert sim.station() == origin

    # Sort by the color of the selected bin.
    task = f.move_cubes(
        state, zone, box, sim.color,
        count, arm, camera)
    items = task["cube_ids"]
    assert len(items) == count
    sim.hold("ASSIGNED", 1.3)

    # Each placement requires a pose check.
    sim.pick(task, arm, items[0], 1)
    sim.pick(task, arm, items[1], 2)
    sim.pick(task, arm, items[2], 3)

    # Check the manifest and the threshold.
    load = f.get_bin_load(state, box)
    assert load["count"] == count
    order = load["waybill_id"]
    assert order and len(state.data["waybills"]) == 1
    sim.hold("WAYBILL_CREATED", 1.8)

    # Confirm arrival before loading.
    f.assign_vehicle(state, order, agv)
    cmd = f.request_pickup(state, order)
    sim.execute(cmd, "AT_PICKUP")

    # Move the box onto the AGV deck.
    cmd = f.request_loading(state, order)
    sim.execute(cmd, "LOAD_CARGO")
    loaded = f.get_waybill(state, order)
    assert loaded["custody_agv_id"] == agv
    assert loaded["cube_ids"] == items
    sim.hold("LOADED", 1.3)

    # Only a loaded vehicle can depart.
    cmd = f.request_delivery(state, order)
    sim.execute(cmd, "DELIVERY")
    dest = rule["destination_station_id"]
    assert sim.station() == dest
    sim.hold("ARRIVED", 1.2)

    # Release custody on unloading.
    cmd = f.request_unloading(state, order)
    sim.execute(cmd, "UNLOAD_CARGO")
    load = f.get_bin_load(state, box)
    assert load["location_id"] == dest
    sim.hold("DELIVERED", 1.4)

    # Return to the original parking bay.
    cmd = f.request_return(state, order)
    sim.execute(cmd, "RETURN")
    final = f.get_waybill(state, order)
    assert final["status"] == "COMPLETED"
    assert state.get("agvs",agv)["status"] == "READY"
    sim.hold("COMPLETED", 3.0)
    return final
