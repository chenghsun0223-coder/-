"""讓本機 LLM 將中文轉成輸送帶分揀計畫，並以共用功能庫合約限制操作與欄位。"""
from urllib.request import Request, build_opener, ProxyHandler
from uuid import uuid4
import json

OPERATIONS = {"UPSERT_SORT_RULE", "SORT_CONVEYOR", "GET_PROGRESS", "GET_ARM_WORK", "GET_WORKSTATION_LOADS",
              "QUERY_ENTITY", "REPORT_ARM_FAULT", "SCHEDULE_ARM_FAULT", "SET_ARM_STATUS", "TAKEOVER_WORK", "SUPPORT_WORK"}


class ConveyorPlanner:
    def __init__(self, session, feedback=None):
        self.session, self.feedback = session, feedback

    def __call__(self, library_prompt, instruction):
        import factory_library as factory
        state = self.session.state.snapshot()
        plan_id = "PLAN_" + uuid4().hex[:16].upper()
        contracts = [{k: op[k] for k in ("op", "required_fields", "optional_fields")}
                     for op in factory.get_operation_catalog() if op["op"] in OPERATIONS]
        context = {key: state[key] for key in ("revision", "arms", "cameras", "bins", "colors", "sorting_rules", "tasks", "batches")}
        context["cubes"] = [{k: cube[k] for k in ("id", "status", "position_m", "detected_color_id", "owner_arm_id", "task_id", "destination_id")}
                            for cube in state["cubes"].values()]
        context["reachable_bins"] = self.session.reachable_destinations()
        context["batch_id"] = self.session.config["batch_id"]
        example = {"schema_version": "dynamic-cell-plan/v1", "plan_id": plan_id,
                   "intent_summary": "啟動目前規則的輸送帶分揀", "expected_revision": state["revision"],
                   "operations": [{"op": "SORT_CONVEYOR", "operation_id": "OP_01", "batch_id": context["batch_id"]}]}
        system = """You control an existing THREE-ARM CONVEYOR factory. Return ONLY a JSON plan.
This is conveyor sorting, never static MOVE_CUBES. Use existing English IDs from CURRENT_STATE.
For 'start conveyor / sort this batch / follow current rules', use SORT_CONVEYOR with the current batch_id.
For changes such as 'red by arm 1 to bin 1', first UPSERT_SORT_RULE for the requested colors only,
then SORT_CONVEYOR to start/resume sorting. All rules use the configured primary camera.
Unobserved cubes are UNKNOWN; this is expected before they pass the RGB inspection point.
SORT_CONVEYOR starts the stream without pretending unknown colors are already observed.
The trusted runtime observes RGB, dispatches newly observed cubes, moves the conveyor to the arm,
pauses the belt during pick/place, and sends reports only after actual 3D motion finishes.
Never create cubes, add completion reports, set coordinates, invent IDs or execute Python.
Keep original batch and destinations during TAKEOVER_WORK or SUPPORT_WORK. A faulted arm cannot receive work.
For queries use GET_PROGRESS or QUERY_ENTITY. If impossible, query progress and explain the reason in Chinese.
Only include actions explicitly requested. Do not generate a new recipe or extra sorting jobs.
Use exactly schema_version, plan_id, intent_summary, expected_revision, operations as root fields.
Use the REQUIRED_PLAN_ID and revision below. Each operation requires op and operation_id.
EXAMPLE_START_PLAN:\n""" + json.dumps(example, ensure_ascii=False)
        system += "\nCONTRACTS:\n" + json.dumps(contracts, ensure_ascii=False)
        system += "\nCURRENT_STATE:\n" + json.dumps(context, ensure_ascii=False)
        system += "\nREQUIRED_PLAN_ID: " + plan_id
        if self.feedback:
            system += "\nPYTHON_REJECTION:\n" + json.dumps(self.feedback, ensure_ascii=False)
        marker = "Your previous format was rejected."
        if marker in library_prompt:
            system += "\n" + library_prompt[library_prompt.rfind(marker):]
        variants = []
        for contract in contracts:
            properties = {"op": {"type": "string", "enum": [contract["op"]]}, "operation_id": {"type": "string"}}
            for field in [*contract["required_fields"], *contract["optional_fields"]]:
                schema = {"type": "string"}
                if field == "count":
                    schema = {"anyOf": [{"type": "integer", "minimum": 1}, {"type": "string", "enum": ["ALL"]}]}
                elif field == "after_placements":
                    schema = {"type": "integer", "minimum": 1}
                properties[field] = schema
            variants.append({"type": "object", "additionalProperties": False,
                             "properties": properties, "required": ["op", "operation_id", *contract["required_fields"]]})
        schema = {"type": "object", "additionalProperties": False, "required": list(example), "properties": {
            "schema_version": {"type": "string", "enum": ["dynamic-cell-plan/v1"]},
            "plan_id": {"type": "string", "enum": [plan_id]}, "intent_summary": {"type": "string"},
            "expected_revision": {"type": "integer", "enum": [state["revision"]]},
            "operations": {"type": "array", "minItems": 1, "maxItems": 8, "items": {"anyOf": variants}}}}
        settings = self.session.settings
        payload = {"model": settings["model"], "system": system, "prompt": instruction,
                   "stream": False, "format": schema, "think": settings["model_thinking"],
                   "options": settings["model_options"], "keep_alive": "5m"}
        request = Request(settings["ollama_url"].rstrip("/") + "/api/generate", data=json.dumps(payload).encode("utf-8"),
                          headers={"Content-Type": "application/json"})
        with build_opener(ProxyHandler({})).open(request, timeout=settings["model_timeout_seconds"]) as response:
            result = json.load(response)
        raw = result.get("response")
        if not isinstance(raw, str):
            raise ValueError("Ollama returned no plan text")
        self.session.log("LLM_RESPONSE", model=settings["model"], instruction=instruction, raw_response=raw)
        return raw
