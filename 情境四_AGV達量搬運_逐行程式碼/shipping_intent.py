"""從使用者原句核對叫車欄位，未明確指定的值不能由模型或料箱位置代填。"""
from decimal import Decimal
import re
import unicodedata


LABELS = {"bin_id": "料箱編號", "origin_station_id": "取貨站（起點）",
          "destination_station_id": "目的站（終點）", "metric": "計量單位（顆或公斤）",
          "threshold": "叫車門檻數值"}

_BIN = r"(?<![A-Z0-9_])BIN_[A-Z0-9_]+"
_STATION = r"(?<![A-Z0-9_])STATION_[A-Z0-9_]+"
_START = (r"(?:起(?:點站?|站|始站|運[站點地])|來源[站點地]|出發[站點地]|出貨[站點地]|"
          r"(?:取貨|取件|提貨|裝貨|領貨|取箱|上貨|裝車|發貨|發車)(?:站|點|地點|地|位置|端))")
_END = (r"(?:去向|目的(?:站|地點|地|端)|終點站?|終站|迄站|送達地點|配送地|"
        r"(?:收貨|卸貨|送達|送貨|交貨|交付|收件|卸車|下貨|到達|到貨|配送)(?:站|點|地點|地|位置|端|方))")
_IS = (r"\s*(?:替我|幫我|我|也|仍|一律|都|均|皆|先|就|再|請)*"
       r"(?:改用|指定|設定|改設|改|設|選擇|選|定|填入|填|放|用|換)?(?:成|為|是|在|=|:)?(?:同一站)?\s*")
_JOIN = r"\s*(?:和|與|及|跟|、|以及)\s*"
_ARROW = r"\s*(?:→|->|=>|到|至|往)\s*"
_DROP = r"(?:下車|卸車|下貨|卸貨|收件|收貨|交貨|交付|收箱|簽收|收到|卸|收)"
_TO = r"(?:送往|送至|送到|送去|送達|改送|寄到|運往|運到|運至|運去|搬往|搬去|搬到|帶去|帶到|交給|改交|交到|交由|交回|送回|運回|載回|直送|直達|配至|載往|載至|載到|發往|開往|前往|抵達|到|至|往)"
_UNDECIDED = r"(?:未定|未確定|沒選|未選|未決定|還沒|不知道|不清楚|未提供|未指定|沒給|沒定|先空著|再說|待定|不要猜|不確定|尚未|稍後|再決定|再確認|暫缺|另行通知|留白)"
_DIGITS = {ch: i for i, ch in enumerate("零一二三四五六七八九")}
_DIGITS.update({"兩": 2, "〇": 0})
_UNITS = {"十": 10, "百": 100, "千": 1000}
_NUMBER = r"(?:\d+(?:\.\d+)?|[零〇一二兩三四五六七八九十百千]+(?:點[零〇一二兩三四五六七八九]+)?)"
_UNIT = r"(?:公斤|公克|千克|KG|G|克|顆|件|個)"
_AMOUNT = re.compile(r"(?<![A-Z0-9_.])([負+\-]?)\s*(" + _NUMBER + r")\s*(" + _UNIT + r")(?![A-Z])")


def number(token):
    """Decode a single literal quantity. Do not round counts or repair invalid values."""
    if token[0].isdigit():
        return Decimal(token)
    whole, _, fraction = token.partition("點")
    if not any(c in _UNITS for c in whole):
        total = int("".join(str(_DIGITS[c]) for c in whole))
    else:
        total, digit, last = 0, None, 10000
        for c in whole:
            if c in _DIGITS:
                if digit:
                    raise ValueError("Ambiguous numeral")
                digit = _DIGITS[c]
            else:
                if _UNITS[c] >= last:
                    raise ValueError("Ambiguous multiplier")
                last = _UNITS[c]
                total += (digit if digit is not None else 1) * last
                digit = None
        total += digit or 0
    return Decimal(str(total) + "." + "".join(str(_DIGITS[c]) for c in fraction))


def _station_role(left, right):
    """Use only the user's directional words next to this occurrence of a station ID."""
    both = _START + _JOIN + _END + "|" + _END + _JOIN + _START
    if re.search("(?:" + both + ")" + _IS + "$", left):
        return {"origin_station_id", "destination_station_id"}

    # Labels can occur on either side of a station name.
    link = r"^(?:作為|當作|是|為|當|設為|當成)\s*(?:新的|本批的|本次的|" + _BIN + r"\s*的)?"
    start = re.search(_START + _IS + "$", left) or re.match(link + _START, right)
    end = re.search(_END + _IS + "$", left) or re.match(link + _END, right)
    pickup = re.match(r"^(?:負責|先|這邊|處|來|去|等|進行|把箱子)?"
                      r"(?:取貨|提貨|領貨|取件|取箱|裝車|裝貨|上車|上貨|出貨|發貨|發車|出發|"
                      r"起運|起程|接走|取走|領走|提走|載走|拿貨|接貨|載貨)", right)
    delivery = re.match(r"^(?:負責|最後|再|處|進行)?" + _DROP + r"(?!走|到|至|往|給)", right)

    # "到 A 取件" is a pickup, while "送到 A" gives a destination.
    if re.search(r"(?:來|去|到|在|往|至)$", left) and re.match(
            r"^(?:取(?!得)|載(?:往|去|到|至|$|[,、。])|接(?:走|貨|箱|$|\s*BIN_)|收走|收\s*BIN_|把箱子送)", right):
        pickup, delivery = True, False
    if re.search(r"(?:去|到|往|在|至)$", left) and re.match(
            r"^(?:把|將|載|接|取)\s*" + _BIN + r"\s*(?:送|運|搬|帶|載|交|到|去|往|至)", right):
        pickup = True
    if re.search(r"(?:請車|叫車|派車|調車)到$", left):
        # A car's first stop is the pickup only if the next leg names a destination.
        onward = (r"^[,、;]?\s*(?:然後|接著|隨後|再|之後)?\s*"
                  r"(?:(?:把|將)\s*(?:整箱(?:貨物|貨)?|該箱|料箱|箱子|這箱|貨物|" + _BIN + r")\s*)?"
                  r"(?:送|載|運|搬|帶)(?:往|至|去|到|回)\s*" + _STATION)
        if not delivery and re.match(onward, right):
            pickup = True
    if re.search(r"(?:請車|叫車|派車|通知車子|調車|派輛車)(?:來|去)$", left) and not delivery:
        pickup = True
    pick_word = r"(?:取貨|拿貨|提貨|取件|裝貨|接貨)"
    after_pick = delivery and re.search(_STATION + r"\s*" + pick_word + "去$", left)
    if not after_pick and re.search(pick_word + r"(?:也|就|請車|叫車|派車)?(?:到|在|去)$", left):
        pickup = True

    if pickup and re.search(r"(?:送|運|載|交|寄)(?:至|往|到|去)$", left):
        return None
    start = start or pickup or re.search(r"(?:從|(?<!交)由|自|始於)$", left)
    end = end or delivery or (not pickup and re.search(_TO + "$", left))
    if re.search(r"(?:搬|送|運|載|寄)(?:\s*" + _BIN + r")?\s*去$", left) and not pickup:
        end = True
    # Explicit locative constructions, never a location looked up from the factory.
    if not end and ((re.search(r"在\s*$", left) and re.match(r"^(?:等取|等車|有一箱|待取|集滿|滿|湊到|累計|裝到|累積)", right))
                    or (re.search(_BIN + r"\s*(?:先)?(?:放|停)在\s*$", left)
                        and re.match(r"^(?:[,、。]|等|先|準備)", right))
                    or re.match(r"^這邊的\s*" + _BIN, right)):
        start = True
    # The "到" after a route label introduces the whole route, not its endpoint.
    if re.search(r"(?:路線|路徑|方向|區間)(?:改|調整)?到$", left) and re.match(r"^(?:→|->|=>)", right):
        end = False
    if start and end:
        return None
    return {"origin_station_id"} if start else {"destination_station_id"} if end else set()


def _paired_labels(prefix):
    # Match two labels and two IDs in the order stated, including the reverse order.
    start = "(?:" + _START + r"|取貨|取件|出發|上貨|裝貨)"
    end = "(?:" + _END + r"|送貨|收貨|目的|交貨|卸貨)"
    suffix = (r"[\s、,]*(?:(?:分別|依序|依次|按順序)\s*(?:是|為|填入|填|設為|指定為)?"
              r"|填入|填|設為|是|為)\s*:?$")
    if re.search(start + _JOIN + end + suffix, prefix):
        return "origin_station_id", "destination_station_id"
    if re.search(end + _JOIN + start + suffix, prefix):
        return "destination_station_id", "origin_station_id"
    return None


def _route(text):
    mentions = list(re.finditer(_STATION, text))
    if not mentions:
        return {}
    roles = []
    origin, dest = "origin_station_id", "destination_station_id"
    for mention in mentions:
        left = text[:mention.start()].rstrip()
        right = text[mention.end():].lstrip()
        if re.search(r"(?:不要|(?<!分)別|不從|不是|排除|或|例如|可能|暫定|假設|不送|不去)[^,。;!?]{0,6}$", left):
            return {}
        role = _station_role(left, right)
        if role is None:
            return {}
        roles.append(role)
    for i, (a, b) in enumerate(zip(mentions, mentions[1:])):
        between = text[a.end():b.start()]
        prefix = text[:a.start()].rstrip()
        if re.fullmatch(_ARROW, between):
            if dest in roles[i] or origin in roles[i+1]:
                return {}
            roles[i].add(origin)
            roles[i+1].add(dest)
        elif re.fullmatch(_JOIN, between) or between.strip() == ",":
            labels = _paired_labels(prefix)
            if labels:
                first, second = labels
                if (roles[i] and first not in roles[i]) or (roles[i+1] and roles[i+1] != {second}):
                    return {}
                roles[i], roles[i+1] = {first}, {second}
    result = {}
    for mention, assigned in zip(mentions, roles):
        if not assigned and not any(other and m.group() == mention.group() for m, other in zip(mentions, roles)):
            return {}
        for field in assigned:
            if field in result and result[field] != mention.group():
                return {}
            result[field] = mention.group()
    for field, role in [(origin, _START), (dest, _END)]:
        if re.search(role + r"[^,。;!?]{0,8}" + _UNDECIDED, text):
            result.pop(field, None)
    return result


def _uncertain_amount(text, match):
    prefix = text[:match.start()].rstrip()
    # "設一個規則" describes the rule, not the amount of cargo.
    if match.group(3) == "個" and re.match(
            r"\s*(?:新的?)?(?:自動)?(?:派車|叫車|出貨|運輸|運送|配送|搬運|件數|重量|淨重)?"
            r"(?:制|規則|條件|標準|門檻|設定|指令|料箱|箱子|站點|任務|問題|方案|計畫|數字|數量)", text[match.end():]):
        return True
    # An ID suffix in BIN_01 is not the first endpoint of a numeric range.
    interval = re.search(r"(?<![A-Z0-9_.])" + _NUMBER + r"\s*(?:到|至|或(?:者|是)?|~|-|–|—|、)$", prefix)
    # "箱內一到 2600 g 即叫車" is a trigger. Bare ranges remain ambiguous.
    trigger = (re.search(r"(?:重量|淨重|貨重|數量)一到$", prefix) or
               (re.search(r"(?:^|[,。;!?]|箱內|箱中|箱裡)\s*一到$", prefix)
                and re.match(r"\s*[,、]?\s*(?:便|即|就|馬上|立刻)", text[match.end():])))
    return ((interval and not (trigger and match.group(2)[0].isdigit()))
            or (match.group(1) == "-" and re.search(r"(?<![A-Z0-9_.])\d$", prefix))
            or re.search(r"幾顆|幾件|幾公斤|門檻未定|不要替我選|例如|假設|(?<!預)約|大概|大致|左右|上下浮動|介於|暫定|差不多", text)
            or re.search(r"(?:門檻|數量|數值|重量|單位|計量方式)[^,。;!?]{0,6}" + _UNDECIDED, text)
            or re.match(r"(?:或(?:者|是)?|到|至|~|[-–—])\s*" + _NUMBER, text[match.end():]))


def explicit_fields(instruction):
    text = unicodedata.normalize("NFKC", instruction).upper().replace("−", "-")
    if re.search(r"先別設定|不要設定|不必設定|不要叫車|只查|僅查|如果|假設|例如|舉例|可能是|也許|僅供示範|取消設定|"
                 r"只要查|僅需查|只需查|只看(?:庫存|箱況|存量)|不要變更|不要儲存|別設定|不設定|不要從|不確定是否|暫不設定|取消叫車|勿執行|先不要|不要用|不要選|只是範例|不准設定|僅供參考|別用|不要送|不要運|先不派|別把|別改|別設|別執行|不要執行|不要真的|不用派|別派車|不要出車|尚未確認是否|不要派|並非|不需要派|不必派|取消派車|不要改|暫停叫車|不必修改", text):
        return {}
    fields = _route(text)
    bins = set(re.findall(_BIN, text))
    if len(bins) == 1 and not re.search(r"(?:料箱|箱號)[^,。!?]{0,8}" + _UNDECIDED, text):
        fields["bin_id"] = next(iter(bins))
    amounts = list(_AMOUNT.finditer(text))
    if len(amounts) == 1:
        match = amounts[0]
        sign, token, unit = match.groups()
        fields["metric"] = "COUNT" if unit in ("顆", "件", "個") else "WEIGHT_KG"
        # A range, hypothetical example or an undecided quantity is not a threshold.
        if _uncertain_amount(text, match) or re.search(r"(?:別用|不要|不採|不是|不選|或(?:者|是)?|可能)\s*$", text[:match.start()]):
            return fields
        try:
            value = number(token)
        except ValueError:
            return fields
        if sign in ("負", "-"):
            value = -value
        if unit in ("公克", "克", "G"):
            value /= 1000
        fields["threshold"] = value
    elif not amounts:
        if re.search(r"幾顆|幾件|件數|顆數|COUNT", text):
            fields["metric"] = "COUNT"
        elif re.search(r"公斤|公克|淨重|重量|WEIGHT_KG", text):
            fields["metric"] = "WEIGHT_KG"
    return fields


def missing_fields(fields):
    return [key for key in LABELS if key not in fields]


def matches(fields, args):
    if missing_fields(fields) or set(args) != set(LABELS):
        return False
    value = args["threshold"]
    return (type(value) in (int, float) and Decimal(str(value)) == fields["threshold"]
            and all(args[k] == fields[k] for k in LABELS if k != "threshold"))
