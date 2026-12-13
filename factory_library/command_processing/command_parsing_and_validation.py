"""沿用受限 LLM 與 Ollama 呼叫、JSON 解析及白名單驗證，以原子交易執行核准計畫。"""
from collections.abc import Mapping
from copy import deepcopy
from inspect import signature
import json
import os
import re
from urllib.request import Request, urlopen

from ..state_tracking.progress_and_event_log import (
    FactoryState, FactoryError, atomic, require, identifier, positive, fingerprint,
)


def _unique_pairs(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, "DUPLICATE_JSON_KEY", f"JSON 欄位 {key} 重複。")
        result[key] = value
    return result


def parse_plan_json(raw_response):
    """相容舊版 JSON 物件、Markdown JSON 區塊及帶文字的模型回覆；拒絕重複欄位及多份計畫。"""
    if isinstance(raw_response, Mapping):
        plan = deepcopy(dict(raw_response))
        fingerprint(plan)
        return plan
    require(isinstance(raw_response, str), "INVALID_JSON", "模型回覆必須是 JSON 字串或物件。")
    text = raw_response.strip()
    fenced = re.fullmatch(r"```(?:json)?\s*(.*?)\s*```", text, re.DOTALL | re.IGNORECASE)
    if fenced:
        text = fenced.group(1).strip()
    start = text.find("{")
    require(start >= 0, "INVALID_JSON", "模型回覆沒有 JSON 物件。")

    def invalid_constant(value):
        raise FactoryError("INVALID_JSON", f"JSON 不接受 {value}。")

    decoder = json.JSONDecoder(object_pairs_hook=_unique_pairs, parse_constant=invalid_constant)
    try:
        plan, end = decoder.raw_decode(text[start:])
    except json.JSONDecodeError as error:
        raise FactoryError("INVALID_JSON", f"JSON 解析失敗：{error.msg}") from error
    require("{" not in text[start + end:], "MULTIPLE_PLANS", "一次只接受一份 JSON 計畫。")
    require(isinstance(plan, dict), "INVALID_PLAN", "計畫必須是物件。")
    return plan


def _shape(plan):
    from ..function_entry import OPERATIONS
    require(isinstance(plan, dict), "INVALID_PLAN", "計畫必須是物件。")
    required = {"schema_version", "plan_id", "intent_summary", "operations"}
    require(required <= plan.keys() and not (plan.keys() - required - {"expected_revision"}),
            "INVALID_PLAN_FIELDS", "計畫欄位須為 schema_version、plan_id、intent_summary、operations，可另有 expected_revision。")
    require(plan["schema_version"] in {"dynamic-cell-plan/v1", "factory-plan/v1"}, "INVALID_SCHEMA", "不支援此計畫格式版本。")
    identifier(plan["plan_id"], "plan_id")
    require(isinstance(plan["intent_summary"], str) and plan["intent_summary"].strip(), "INVALID_SUMMARY", "須提供計畫摘要。")
    if "expected_revision" in plan:
        positive(plan["expected_revision"], "expected_revision", integer=True, allow_zero=True)
    require(isinstance(plan["operations"], list) and plan["operations"], "EMPTY_PLAN", "計畫須包含至少一筆允許的操作。")
    seen, generated = set(), []
    reserved = {op.get("operation_id") for op in plan["operations"]
                if isinstance(op, dict) and isinstance(op.get("operation_id"), str)}
    for index, operation in enumerate(plan["operations"], 1):
        require(isinstance(operation, dict) and isinstance(operation.get("op"), str)
                and operation["op"] in OPERATIONS, "UNAPPROVED_OPERATION", "計畫含不允許的操作；實際完成回報不能由 LLM 宣告。")
        if "operation_id" not in operation:
            sequence = index
            while f"AUTO_OP_{sequence:03d}" in reserved:
                sequence += 1
            operation["operation_id"] = f"AUTO_OP_{sequence:03d}"
            reserved.add(operation["operation_id"])
            generated.append(operation["operation_id"])
        identifier(operation["operation_id"], "operation_id")
        require(operation["operation_id"] not in seen, "DUPLICATE_OPERATION_ID", "同一計畫的 operation_id 不可重複。")
        seen.add(operation["operation_id"])
        function = OPERATIONS[operation["op"]]
        params = {k: v for k, v in operation.items() if k not in {"op", "operation_id"}}
        try:
            signature(function).bind(None, **params)
        except TypeError as error:
            raise FactoryError("INVALID_OPERATION_FIELDS", f"{operation['op']}：{error}") from error
        for key, value in params.items():
            if (key == "id" or key.endswith("_id")) and value is not None:
                identifier(value, key)
            elif key.endswith("_ids") and value is not None:
                require(isinstance(value, list), "INVALID_IDS", f"{key} 必須是 ID 陣列。")
                for item in value:
                    identifier(item, key)
    return generated


@atomic
def _commit_plan(state, raw_plan):
    from ..function_entry import OPERATIONS
    from ..arm_operations.sorting_and_transfer import validate_routing
    plan = parse_plan_json(raw_plan)
    generated = _shape(plan)
    sig = fingerprint(plan)
    previous = state.data["plans"].get(plan["plan_id"])
    if previous:
        require(previous["fingerprint"] == sig, "PLAN_ID_CONFLICT", "同一 plan_id 帶有不同內容。")
        return previous["result"]
    # expected_revision 維持完整狀態版本格式；其後若只有位置回報，
    # 允許在本交易鎖內重新執行各功能的最新狀態、位置與可達性檢查。
    planning_revision = state.data.get("planning_revision", state.data["revision"])
    require("expected_revision" not in plan or
            planning_revision <= plan["expected_revision"] <= state.data["revision"],
            "STALE_PLAN", "設備、工作歸屬或設定已變更，或計畫版本無效，請讀取最新狀態後重新規劃。")
    state._staging_plan = True
    results = []
    try:
        for operation in plan["operations"]:
            params = {k: v for k, v in operation.items() if k not in {"op", "operation_id"}}
            results.append({"operation_id": operation["operation_id"], "op": operation["op"],
                            "result": OPERATIONS[operation["op"]](state, **params)})
        validate_routing(state)
    finally:
        state._staging_plan = False
    result = {"accepted": True, "valid": True, "plan_id": plan["plan_id"], "errors": [],
              "warnings": (["已補上追蹤用 operation_id：" + ", ".join(generated)] if generated else []),
              "predicted_revision": state.data["revision"] + 1, "results": results}
    state.data["plans"][plan["plan_id"]] = {"fingerprint": sig, "result": deepcopy(result)}
    state.emit("PLAN_ACCEPTED", [plan["plan_id"]], operations=[o["op"] for o in plan["operations"]])
    return result


def execute_plan(state, plan):
    """拒絕時回傳原因且完整回滾；接受表示設定或要求已登錄，不代表模擬器動作完成。"""
    try:
        return _commit_plan(state, plan)
    except (FactoryError, ValueError, TypeError, KeyError) as error:
        return {"accepted": False, "valid": False, "code": getattr(error, "code", "INVALID_ARGUMENT"),
                "errors": [str(error)], "results": [], "predicted_revision": state.snapshot()["revision"]}


def validate_plan(state, plan):
    """在獨立記憶體副本驗證整份計畫；不發送控制器要求，也不改動原工廠。"""
    candidate = FactoryState()
    candidate.data = state.snapshot()
    return execute_plan(candidate, plan)


def build_system_prompt(state):
    from ..function_entry import get_operation_catalog
    current = state.snapshot()
    for key in ("plans", "reports", "events", "sequence"):
        current.pop(key, None)
    current["commands"] = {cid: {k: c.get(k) for k in ("id", "kind", "status", "payload", "dispatch_status", "dispatch_reason")}
                           for cid, c in current["commands"].items() if c["status"] not in {"COMPLETED", "CANCELLED"}}
    return """You translate Chinese or English instructions into one bounded factory plan.
Return one JSON object with schema_version=dynamic-cell-plan/v1, plan_id, intent_summary, operations,
and expected_revision equal to CURRENT_STATE.revision. Each operation needs op and operation_id.
Use only APPROVED_OPERATIONS and exactly their documented fields. All equipment IDs, operation names,
status values and fault codes use uppercase ASCII English IDs. Quantity fields are JSON integers, never
booleans or numeric strings; ALL is permitted only where the contract allows it.
Read actual cube IDs, camera observations, owners, destinations and cargo custody from CURRENT_STATE.
Never infer detected color from a cube ID, recipe, material or creation order. Unknown remains unknown.
Choose the arm, support quantity and AGV explicitly from available reachable devices; do not invent IDs.
Preserve the original batch, cube IDs and destinations during takeover or support. Never claim held,
requested or completed cubes again. A support count affects only that many unpicked cubes.
Action requests do not imply grasp, placement, arrival, loading, unloading or handover completion.
Loaded cargo remains on a failed AGV until a trusted physical report confirms handover or unloading.
If data, weight, reachability, available equipment or co-location is missing, use queries or WAIT_WAYBILL
with a clear reason; do not fake a successful action or guess a destination. Unsupported or ambiguous
requests return operations=[] with a clear intent_summary so Python rejects them.
Never emit Python, source code, paths, arbitrary poses, callbacks or trusted physical reports.
APPROVED_OPERATIONS:
""" + json.dumps(get_operation_catalog(), ensure_ascii=False) + "\nCURRENT_STATE:\n" + json.dumps(current, ensure_ascii=False, allow_nan=False)


def _request_model(model, system, instruction):
    if isinstance(model, str) and model.strip():
        endpoint = os.environ.get("LLM_DYNAMIC_CELL_OLLAMA_URL", "http://127.0.0.1:11434/api/generate").strip()
        require(bool(endpoint), "INVALID_LLM_ENDPOINT", "Ollama 網址不可為空。")
        endpoint = endpoint.rstrip("/")
        if not endpoint.endswith("/api/generate"):
            endpoint += "/api/generate"
        timeout = int(os.environ.get("LLM_DYNAMIC_CELL_OLLAMA_TIMEOUT_SECONDS", "240"))
        positive(timeout, "LLM timeout", integer=True)
        payload = {"model": model.strip(), "system": system, "prompt": instruction,
                   "stream": False, "format": "json", "options": {"temperature": 0}}
        request = Request(endpoint, data=json.dumps(payload).encode("utf-8"),
                          headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(request, timeout=timeout) as response:
            result = json.loads(response.read().decode("utf-8"))
        require(isinstance(result, dict) and isinstance(result.get("response"), str), "INVALID_LLM_RESPONSE", "Ollama 沒有回傳 response 文字。")
        return result["response"]
    generate = getattr(model, "generate", None)
    require(callable(generate) or callable(model), "INVALID_MODEL", "model 須為 Ollama 名稱、callable 或具有 generate() 的物件。")
    return generate(system, instruction) if callable(generate) else model(system, instruction)


def plan_instruction(state, instruction, model):
    """呼叫真正的 LLM 並驗證計畫；相容注入的模型函式，格式錯誤最多請同一模型重答一次。"""
    require(isinstance(instruction, str) and instruction.strip(), "EMPTY_INSTRUCTION", "中文或英文指令不可為空。")
    snapshot = FactoryState()
    snapshot.data = state.snapshot()
    system = build_system_prompt(snapshot)
    raw, plan = None, None
    for attempt in range(2):
        try:
            raw = _request_model(model, system, instruction)
            plan = parse_plan_json(raw)
            plan.setdefault("expected_revision", snapshot.data["revision"])
            validation = validate_plan(snapshot, plan)
            if validation["accepted"]:
                return {"accepted": True, "raw_response": raw, "plan": plan, "validation": validation}
            if validation.get("code") not in {"INVALID_PLAN_FIELDS", "INVALID_OPERATION_FIELDS", "INVALID_JSON", "EMPTY_PLAN", "INVALID_SCHEMA"}:
                return {"accepted": False, "raw_response": raw, "plan": plan, "validation": validation}
            reason = validation["errors"]
        except Exception as error:
            reason = [str(error)]
            if not isinstance(error, (FactoryError, ValueError)):
                break
        system += "\nYour previous format was rejected. Return the same requested factory decision using the contract: " + json.dumps(reason, ensure_ascii=False)
    return {"accepted": False, "raw_response": raw, "plan": plan,
            "validation": {"accepted": False, "valid": False, "errors": reason}}


def execute_instruction(state, instruction, model):
    result = plan_instruction(state, instruction, model)
    if result["accepted"]:
        result["execution"] = execute_plan(state, result["plan"])
        result["accepted"] = result["execution"]["accepted"]
    return result
