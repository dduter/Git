// 반입 라인 모니터 화면. 모니터 서버의 /events (SSE) 를 받아 이벤트가 올 때마다 다시 그립니다.
// 연결하면 전체 상태(state)가 먼저 오고, 그 뒤로 바뀐 드럼(drum) · 내린 드럼(drop) · 요약(summary) · 연결(feed) · 실시간 영상(live) ·
// 팔레트 자리(yard) 가 옵니다. 탭은 분류(검사 · 게이트) · 적재(ARM #1 · Forklift C) · 재포장(ARM #2 · ARM #3) 이고 주소의 #classify ·
// #pallet · #repack 로 기억합니다.
"use strict";
const MONITOR_BASE = location.pathname.startsWith("/inspection/") ? "/inspection" : "";
function monitorUrl(url) { return url && url.startsWith("/") ? MONITOR_BASE + url : url; }

const KIND = { intermediate: "중준위", low: "저준위", recheck: "재검출 필요", unknown: "판단 불가" };
const CAMERA = { gate: "게이트 D455", entrance: "입구 D455" };
const LABEL_STATUS = {
  PASS: ["good", "✓", "PASS · 반입 목록과 일치"],
  MISMATCH: ["critical", "✕", "MISMATCH · 종류가 목록과 다름"],
  UNREGISTERED: ["critical", "✕", "UNREGISTERED · 목록에 없는 번호"],
  CODE_CONFLICT: ["critical", "✕", "CODE_CONFLICT · 바코드와 숫자가 다름"],
  RECHECK: ["warning", "!", "RECHECK · 재검출 필요"],
  RETAKE: ["warning", "!", "RETAKE · 다시 찍기"],
};
const ROUTE = {
  straight: ["good", "✓", "직진 · 로봇 픽업"],
  decon: ["serious", "⚠", "제염 부스"],
  divert: ["critical", "✕", "우회 터널"],
};
const STATE = { on_belt: "투입됨", inspecting: "검사 중", judged: "게이트 판정", done: "라인 통과" };
const LANES = ["intermediate", "low", "unknown"];
const METER_MAX = 2.0;      // 배율 막대의 오른쪽 끝 (임계값의 2 배)

const S = { drums: new Map(), summary: null, run: null, feed: null, live: new Map(), pinned: null, mode: "map",
            tab: "classify", pins: { pallet: null, repack: null }, yard: null,
            sse: "connecting", rendererError: null };

// ------------------------------------------------------------------ 도우미
function esc(value) {
  return String(value ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
}
function ratioText(r) {         // 임계값(1×) 바로 옆은 셋째 자리까지 (0.997 이 "1.00× 정상" 으로 보이지 않게)
  if (r == null) return "–";
  return `${r.toFixed(Math.abs(r - 1) < 0.005 ? 3 : 2)}×`;
}
function badge(kind, icon, text, title) {
  return `<span class="badge ${kind}"${title ? ` title="${esc(title)}"` : ""}><span class="icon" aria-hidden="true">${icon}</span>${esc(text)}</span>`;
}
function kindChip(kind) {
  const lane = kind === "intermediate" || kind === "low" ? kind : "unknown";
  return `<span class="chip"><span class="kdot k-${lane}" aria-hidden="true"></span>${esc(KIND[kind] || "라벨 미판독")}</span>`;
}
function img(src, alt, cls = "") {
  return src ? `<img src="${esc(monitorUrl(src))}" alt="${esc(alt)}"${cls ? ` class="${cls}"` : ""}>` : "";
}
function viewName(v) {
  const cam = CAMERA[v.camera] || v.camera || "카메라";
  return v.upstream == null ? `${cam} · ${v.name}` : `${cam} · 게이트 앞 ${Number(v.upstream).toFixed(2)} m`;
}

function labelBadge(label) {
  if (!label) return badge("neutral", "…", "라벨 판독 대기");
  if (!label.found) return badge("warning", "!", `라벨 못 찾음 (${label.tries} 장)`);
  const [k, i, t] = LABEL_STATUS[label.status] || ["neutral", "?", label.status || "판독 결과 없음"];
  return badge(k, i, t, label.note);
}
// 형상 채널(깊이)이 있으면 파손은 형상 배율로, 겉면 오염은 색 영상 배율로 정합니다 (게이트 판정과 같은 규칙).
function damageBadge(d) {
  const v = d.verdict || {};
  const shape = d.max_shape_ratio != null;
  const why = (r, name) => (r != null ? ` (${shape ? name + " " : ""}${ratioText(r)})` : "");
  if (v.damaged === true) return badge("critical", "✕", `외형 이상${why(shape ? d.max_shape_ratio : d.max_ratio, "형상")}`);
  if (v.contaminated === true) return badge("serious", "⚠", `겉면 오염${why(d.max_ratio, "색")}`);
  if (v.damaged === false) return badge("good", "✓", `외형 정상${why(shape ? d.max_shape_ratio : d.max_ratio, "형상")}`);
  if (d.flagged === true) return badge("critical", "✕", `이상 의심 ${ratioText(d.max_ratio)}`);
  if (d.flagged === false) return badge("good", "✓", `외형 정상 ${ratioText(d.max_ratio)}`);
  return badge("neutral", "…", "외형 판정 대기");
}
function routeBadge(d) {
  const v = d.verdict;
  if (!v || !v.route) return "";
  const [k, i, t] = ROUTE[v.route] || ["neutral", "→", v.route];
  return badge(k, i, t, (v.reasons || []).join(", "));
}

// ------------------------------------------------------------------ 어느 드럼을 크게 볼지
function focusDrum() {
  if (S.pinned != null && S.drums.has(S.pinned)) return S.drums.get(S.pinned);
  let best = null;
  for (const d of S.drums.values()) if (d.has_data && (!best || d.drum > best.drum)) best = d;   // 가장 최근에 찍힌 드럼
  if (!best) for (const d of S.drums.values()) if (!best || d.drum > best.drum) best = d;
  return best;
}

// ------------------------------------------------------------------ 그리기
function renderConn() {
  const el = document.getElementById("conn");
  let cls = "warning", text = "시뮬레이터 기다리는 중";
  if (S.sse === "error") { cls = "critical"; text = "모니터 서버 끊김 · 다시 연결 중"; }
  else if (S.sse === "connecting") { cls = ""; text = "모니터 서버 연결 중"; }
  else if (S.feed && S.feed.source === "replay") { cls = "good"; text = "다시보기"; }
  else if (S.feed && S.feed.connected) { cls = "good"; text = "시뮬레이터 연결됨"; }
  el.className = `pill ${cls}`;
  el.querySelector(".text").textContent = text;
  const run = S.run;
  let info = "";
  if (run) {
    if (run.source === "replay") info = run.note || "다시보기";
    else info = [run.seed != null ? `seed ${run.seed}` : "", run.interval_sec ? `${run.interval_sec} 초마다 드럼 1 개` : "",
                 (run.models || []).length ? `외형 모델 ${run.models.join(", ")}` : ""].filter(Boolean).join(" · ");
  }
  document.getElementById("run").textContent = info;
}

function renderTiles() {
  const s = S.summary || { drums: 0, lanes: {}, routes: {}, damaged: 0, contaminated: 0, label_pass: 0, label_other: 0 };
  const tile = (label, value, sub = "", dot = "") =>
    `<div class="tile"><div class="label">${dot}${esc(label)}</div><div class="value">${value}</div>${sub ? `<div class="sub">${esc(sub)}</div>` : ""}</div>`;
  const dot = (lane) => `<span class="kdot k-${lane}" aria-hidden="true"></span>`;
  document.getElementById("tiles").innerHTML = [
    tile("검사한 드럼", s.drums),
    tile("중준위", s.lanes.intermediate || 0, "", dot("intermediate")),
    tile("저준위", s.lanes.low || 0, "", dot("low")),
    tile("판독 실패 · 대기", s.lanes.unknown || 0, `PASS 아닌 판독 ${s.label_other || 0}`, dot("unknown")),
    tile("외형 이상", s.damaged || 0, `겉면 오염 ${s.contaminated || 0}`),
    tile("직진", (s.routes || {}).straight || 0, "로봇 픽업"),
    tile("제염", (s.routes || {}).decon || 0, "둘째 분기"),
    tile("우회", (s.routes || {}).divert || 0, "첫 분기"),
  ].join("");
}

function viewTile(v) {
  const src = S.mode === "capture" ? (v.capture || v.map) : (v.map || v.capture);
  const what = S.mode === "capture" || !v.map ? "카메라 원본" : "이상 맵";
  let frame = `<div class="ph">${v.done || v.capture ? "그림 없음" : "촬영 대기"}</div>`;
  if (src) frame = img(src, `${viewName(v)} ${what}`);
  let value = `<span class="icon neutral" aria-hidden="true">…</span><span>판정 대기</span>`;
  if (v.error) value = `<span class="icon critical" aria-hidden="true">✕</span><span>${esc(v.error)}</span>`;
  else if (v.ratio != null) {
    const one = (label, ratio, over, bad) =>
      `<span class="icon ${over ? "critical" : "good"}" aria-hidden="true">${over ? "✕" : "✓"}</span>` +
      `<span>${label}${ratioText(ratio)} ${over ? bad : "정상"}</span>`;
    if (v.shape_ratio != null) {                        // 형상(깊이) 이상 = 파손, 형상은 정상이고 색만 이상 = 겉면 오염
      value = one("형상 ", v.shape_ratio, v.shape_flag === true, "파손") +
              one("색 ", v.ratio, v.flag === true, v.shape_flag === true ? "이상" : "오염");
    } else {
      value = one("", v.ratio, v.flag === true, "이상");
    }
    if (v.ms != null) value += `<span class="extra">${Math.round(v.ms)} ms</span>`;
  }
  const meter = v.shape_ratio != null ? v.shape_ratio : v.ratio;      // 막대: 파손을 정하는 배율
  const meterOver = v.shape_ratio != null ? v.shape_flag : v.flag;
  const pct = meter == null ? 0 : Math.min(100, (meter / METER_MAX) * 100);
  const models = Object.entries(v.models || {}).map(([m, r]) => `${m} ${ratioText(r)}`).join(", ") +
                 (v.shape_ratio != null ? `, 형상 ${ratioText(v.shape_ratio)}` : "");
  return `<figure class="view">
    <div class="frame">${frame}</div>
    <figcaption>
      <div class="view-name">${esc(viewName(v))}</div>
      <div class="meter" role="img" aria-label="임계값 대비 ${esc(ratioText(meter))}" title="${esc(models || "판정 대기")}">
        <span class="fill${meterOver ? " over" : ""}" style="width:${pct.toFixed(1)}%"></span><span class="tick"></span>
      </div>
      <div class="view-val">${value}</div>
    </figcaption>
  </figure>`;
}

function labelSection(d) {
  const L = d.label;
  let found = `<div class="ph">라벨 판독 대기</div>`, foundCap = "카메라에서 찾은 라벨";
  if (L && L.crop) { found = img(L.crop, "카메라에서 찾아 정면으로 편 라벨"); foundCap += " (정면으로 펴서 맞춤)"; }
  else if (L && L.read) { found = img(L.read, "라벨 판독 표시 그림"); foundCap += " (판독 표시 그림)"; }
  else if (L && !L.found) found = `<div class="ph">라벨을 찾지 못했습니다</div>`;
  let recon = `<div class="ph">${L && L.found ? "다시 만들 수 없는 라벨" : "판독 결과 대기"}</div>`;
  if (L && L.recon) recon = img(L.recon, `${KIND[L.kind] || ""} ${L.serial_text || ""} 라벨을 판독 결과로 다시 만든 그림`);
  const tries = (d.readings || []).map((r) => `${r.shot} ${r.found ? (r.status || "읽음") : "못 찾음"}`).join(" · ");
  const parts = [];
  if (L && L.found) parts.push(`${KIND[L.kind] || L.kind} · ${L.serial_text || L.serial || "번호 없음"}`);
  if (L && L.note) parts.push(L.note);
  if (L && L.label_px) parts.push(`화면 속 라벨 폭 ${Math.round(L.label_px)} px`);
  return `<section>
    <h3>라벨 · 검출 결과로 다시 만든 전체 라벨</h3>
    <div class="labels">
      <figure><div class="frame">${found}</div><figcaption>${esc(foundCap)}</figcaption></figure>
      <figure><div class="frame">${recon}</div><figcaption>판독한 종류 · 일련번호로 다시 만든 라벨 (드럼 라벨 생성기와 같은 그림)</figcaption></figure>
    </div>
    ${parts.length ? `<p class="note">${esc(parts.join(" · "))}</p>` : ""}
    ${tries ? `<p class="hint">찍은 라벨: ${esc(tries)}</p>` : ""}
  </section>`;
}

function verdictSection(d) {
  const v = d.verdict;
  if (!v) return "";
  const items = (v.reasons || []).map((r) => `<li>${esc(r)}</li>`).join("");
  const dose = v.dose_measured_msvh != null
    ? `선량 ${Number(v.dose_measured_msvh).toFixed(2)} mSv/h${v.dose_limit_msvh != null ? ` (한도 ${v.dose_limit_msvh})` : ""}` : "";
  const exit = d.exit ? (d.exit.lost ? `이상: ${d.exit.lost}` : `나간 곳: ${(ROUTE[d.exit.route] || [, , d.exit.route])[2]}`) : "";
  return `<section><h3>게이트 판정</h3>
    <div class="badges">${routeBadge(d)}${damageBadge(d)}</div>
    ${items ? `<ul class="reasons">${items}</ul>` : ""}
    ${dose || exit ? `<p class="hint">${esc([dose, exit].filter(Boolean).join(" · "))}</p>` : ""}
    ${stageLink(d)}
  </section>`;
}

function truthLine(d) {
  const t = d.truth;
  if (!t || !Object.keys(t).length) return "";
  const bits = [];
  if (t.label) bits.push(KIND[t.label] || t.label);
  if (t.serial) bits.push(String(t.serial).replace(/^(\d{4})(\d{6})$/, "$1-$2"));
  bits.push(t.damage ? `파손 ${t.damage}` : "파손 없음");
  if (t.contaminated != null) bits.push(t.contaminated ? "겉면 오염" : "오염 없음");
  if (t.dose_measured_msvh != null) bits.push(`선량 ${Number(t.dose_measured_msvh).toFixed(2)} mSv/h`);
  return `<p class="truth">시뮬레이션 정답 (모델은 모름): ${esc(bits.join(" · "))}</p>`;
}

function renderFocus() {
  const el = document.getElementById("focus");
  const d = focusDrum();
  if (!d) {
    el.innerHTML = `<div class="card empty">아직 드럼이 없습니다. 시뮬레이터에서 반입 라인을 재생하거나 <code>monitor_server.py --replay</code> 로 지난 기록을 보세요.</div>`;
    return;
  }
  const L = d.label || {};
  const pinned = S.pinned != null;
  el.innerHTML = `<article class="card">
    <header class="focus-head">
      <div class="ident">
        <span class="drum-no">#${d.drum}</span>
        ${kindChip(L.found ? L.kind : null)}
        <span class="serial">${esc(L.serial_text || L.serial || "")}</span>
        <span class="state">${esc(STATE[d.state] || d.state)}</span>
      </div>
      <div class="badges">${labelBadge(d.label)}${damageBadge(d)}${routeBadge(d)}</div>
      <div class="controls" role="group" aria-label="보기">
        <button type="button" class="ghost" data-mode="map" aria-pressed="${S.mode === "map"}">이상 맵</button>
        <button type="button" class="ghost" data-mode="capture" aria-pressed="${S.mode === "capture"}">카메라 원본</button>
        <button type="button" class="ghost" id="follow" aria-pressed="${!pinned}">${pinned ? "최신 드럼 따라가기" : "최신 드럼 따라가는 중"}</button>
      </div>
    </header>
    <section>
      <h3>파손 상태 · 장면별 이상 맵</h3>
      <div class="views">${(d.views || []).map(viewTile).join("") || `<div class="ph">외형 검사 장면 없음</div>`}</div>
      <p class="hint">이상 맵은 검사 서버(이상 탐지 모델)가 그린 것으로, 붉을수록 정상 드럼 기준과 많이 다른 곳입니다. 배율은 임계값 대비이고 세로 선이 임계값(1×)입니다. 형상(깊이 영상)이 임계값을 넘으면 파손, 형상은 정상인데 색 영상만 넘으면 겉면 오염으로 봅니다. 막대는 파손을 정하는 형상 배율입니다 (형상 채널이 없으면 색 영상 배율).</p>
    </section>
    ${labelSection(d)}
    ${verdictSection(d)}
    ${truthLine(d)}
  </article>`;
}

function miniCard(d, focusId) {
  const L = d.label || {};
  const worst = (d.views || []).filter((v) => v.map || v.capture).sort((a, b) => (b.ratio ?? -1) - (a.ratio ?? -1))[0];
  const thumbs = [
    `<div class="thumb">${L.recon ? img(L.recon, "다시 만든 라벨") : `<span class="ph">라벨 ${L.found === false ? "못 찾음" : "대기"}</span>`}</div>`,
    `<div class="thumb">${worst ? img(worst.map || worst.capture, `${viewName(worst)} 이상 맵`) : `<span class="ph">외형 대기</span>`}</div>`,
  ].join("");
  return `<li><button type="button" class="mini" data-drum="${d.drum}" aria-current="${d.drum === focusId}">
    <div class="mini-top"><b>#${d.drum}</b><span class="serial">${esc(L.serial_text || L.serial || "")}</span><span class="state">${esc(STATE[d.state] || "")}</span></div>
    <div class="mini-imgs">${thumbs}</div>
    <div class="mini-badges">${labelBadge(d.label)}${damageBadge(d)}${routeBadge(d)}</div>
  </button></li>`;
}

function renderLanes() {
  const focus = focusDrum();
  const focusId = focus ? focus.drum : null;
  const sorted = [...S.drums.values()].sort((a, b) => b.drum - a.drum);
  for (const lane of LANES) {
    const root = document.querySelector(`.lane[data-lane="${lane}"]`);
    const drums = sorted.filter((d) => d.lane === lane);
    root.querySelector(".count").textContent = `${drums.length}`;
    root.querySelector(".lane-list").innerHTML = drums.length
      ? drums.map((d) => miniCard(d, focusId)).join("") : `<li class="lane-empty">없음</li>`;
  }
}

function renderTable() {
  const rows = [...S.drums.values()].sort((a, b) => b.drum - a.drum).map((d) => {
    const L = d.label || {};
    const v = d.verdict || {};
    const outward = v.damaged === true ? "이상" : v.contaminated === true ? "겉면 오염" : v.damaged === false ? "정상"
      : d.flagged === true ? "이상 의심" : d.flagged === false ? "정상" : "대기";
    const label = !d.label ? "대기" : L.found ? (L.status || "") : "못 찾음";
    const stage = (name) => { const st = d.stages && d.stages[name]; return st && st.status ? (STAGE_STATUS[st.status] || [, , st.status])[2] : "–"; };
    return `<tr><td>#${d.drum}</td><td>${esc(L.found ? (KIND[L.kind] || L.kind) : "–")}</td><td class="serial">${esc(L.serial_text || "–")}</td>
      <td>${esc(label)}</td><td class="num">${esc(ratioText(d.max_ratio))}</td><td>${esc(outward)}</td>
      <td>${esc(v.route ? (ROUTE[v.route] || [, , v.route])[2] : "–")}</td><td>${esc(STATE[d.state] || d.state)}</td>
      <td>${esc(stage("pallet"))}</td><td>${esc(stage("repack"))}</td></tr>`;
  });
  document.getElementById("table-body").innerHTML = rows.join("") || `<tr><td colspan="10" class="muted">없음</td></tr>`;
}

// ------------------------------------------------------------------ 적재 · 재포장 탭
// 실행부의 monitor_taps.py 가 보낸 단계(step)마다 판단 근거(잰 값 · 기준 · 판정)와 그 단계에서 찍은 사진을 보여 줍니다.
const TABS = ["classify", "pallet", "repack"];
const STEPS = {
  pallet: [["grade", "팔레트 · 자리 정하기"], ["palletize", "ARM #1 집어 놓기"], ["exchange", "팔레트 교체 · 보관"]],
  repack: [["stand", "받침 위 카메라 · 집을 자리"], ["overpack", "오버팩 위 카메라 · 구멍 방위"], ["pack", "ARM #2 오버팩에 넣기"],
           ["lid_view", "덮개 받침 카메라 · 볼트 방위"], ["lid_turn", "덮개 돌릴 각"], ["lid", "ARM #2 덮개 덮기"],
           ["bolt_view", "ARM #3 손목 카메라 · 볼트 좌표"], ["bolts", "ARM #3 볼트 체결"]],
};
const STAGE_STATUS = {
  picking: ["neutral", "…", "ARM #1 이 집는 중"], placed: ["good", "✓", "팔레트에 놓음"], not_grasped: ["critical", "✕", "잡지 못함"],
  dropped: ["critical", "✕", "놓지 못함"], stand_in: ["warning", "!", "대역이 치움"], picked_up: ["neutral", "→", "지게차로 옮기는 중"],
  stored: ["good", "✓", "저장 구역 보관"],
  measuring: ["neutral", "…", "위치 재는 중"], packed: ["good", "✓", "오버팩에 넣음"], stand_in_packed: ["warning", "!", "대역이 넣음"],
  lid_on: ["good", "✓", "덮개 덮음"], sealed: ["good", "✓", "볼트 체결 완료"], problem: ["critical", "✕", "체결 문제"],
};
const STOPPED_BY = { torque: "토크 감지", depth: "깊이 도달", turns: "회전 수 도달", timeout: "시간 초과" };
const STAGE_EMPTY = {
  pallet: "아직 직진(로봇 픽업)으로 간 드럼이 없습니다. ARM #1 이 드럼을 집기 시작하면 여기에 판단 근거와 팔레트 사진이 쌓입니다.",
  repack: "아직 우회 터널(재포장)로 간 드럼이 없습니다. 받침에 서면 상단 카메라 사진부터 쌓입니다.",
};

function inStage(d, stage) {
  if (d.stages && d.stages[stage]) return true;
  const route = d.verdict && d.verdict.route;
  return stage === "pallet" ? route === "straight" : route === "divert";
}
function stageDrums(stage) {
  return [...S.drums.values()].filter((d) => inStage(d, stage)).sort((a, b) => b.drum - a.drum);
}
function stageFocus(stage) {          // 고정한 드럼, 아니면 이 공정에서 가장 최근에 소식이 온 드럼
  const pin = S.pins[stage];
  if (pin != null && S.drums.has(pin)) return S.drums.get(pin);
  let best = null, when = -1;
  for (const d of S.drums.values()) {
    const st = d.stages && d.stages[stage];
    if (st && st.updated != null && st.updated > when) { best = d; when = st.updated; }
  }
  return best || stageDrums(stage)[0] || null;
}
function stageBadge(d, stage) {
  const st = d.stages && d.stages[stage];
  if (!st || !st.status) return badge("neutral", "…", stage === "pallet" ? "ARM #1 대기" : "재포장 대기");
  const [k, i, t] = STAGE_STATUS[st.status] || ["neutral", "?", st.status];
  return badge(k, i, t);
}
function okMark(ok) {
  if (ok === true) return `<span class="mark good"><span class="icon" aria-hidden="true">✓</span>기준 안</span>`;
  if (ok === false) return `<span class="mark critical"><span class="icon" aria-hidden="true">✕</span>기준 밖</span>`;
  return `<span class="mark neutral">참고</span>`;
}
function checksTable(checks) {
  if (!checks || !checks.length) return "";
  const rows = checks.map((c) => `<tr><th scope="row">${esc(c.name)}${c.note ? `<div class="sub">${esc(c.note)}</div>` : ""}</th>
    <td class="num">${esc(c.value ?? "–")}</td><td class="lim">${esc(c.limit ?? "")}</td><td>${okMark(c.ok)}</td></tr>`).join("");
  return `<table class="checks"><thead><tr><th scope="col">판단 근거</th><th scope="col" class="num">잰 값</th>
    <th scope="col">기준</th><th scope="col">판정</th></tr></thead><tbody>${rows}</tbody></table>`;
}
function photoFig(p) {
  const time = p.t != null ? ` · t = ${Number(p.t).toFixed(1)} s` : "";
  return `<figure class="photo"><a href="${esc(p.url)}" target="_blank" rel="noopener" title="원본 크기로 열기">${img(p.url, p.caption || p.name)}</a>
    <figcaption>${esc(p.caption || p.name)}${esc(time)}</figcaption></figure>`;
}
function num(v, digits = 0, unit = "") { return v == null ? "–" : `${Number(v).toFixed(digits)}${unit ? " " + unit : ""}`; }
function boltTable(data) {           // 볼트 체결: 볼트마다 멈춘 이유 · 토크 · 머리 높이 오차
  const rows = ((data || {}).bolts || []).slice().sort((a, b) => a.bolt - b.bolt);
  if (!rows.length) return "";
  const within = data.seated_within_mm, below = data.seated_below_mm;
  const band = within == null ? "" : below == null ? ` (체결 = 머리 높이가 다 조인 높이 ± ${Number(within).toFixed(1)} mm 안)`
    : ` (체결 = 머리 높이가 다 조인 높이 위 ${Number(within).toFixed(1)} mm ~ 아래 ${Number(below).toFixed(1)} mm 안)`;
  const body = rows.map((b) => `<tr><th scope="row">볼트 ${esc(b.bolt)}</th>
    <td>${esc(STOPPED_BY[b.stopped_by] || b.stopped_by || "–")}</td><td class="num">${esc(num(b.torque_nm, 1, "N·m"))}</td>
    <td class="num">${esc(num(b.seconds, 1, "s"))}</td>
    <td class="num">${esc(b.head_error_mm == null ? "–" : `${Number(b.head_error_mm) >= 0 ? "+" : ""}${Number(b.head_error_mm).toFixed(2)} mm`)}</td>
    <td class="num">${esc(num(b.clamp_n, 0, "N"))}</td><td>${okMark(b.seated === true ? true : b.seated === false ? false : null)}</td>
    <td class="num">${esc(b.attempt && b.attempt > 1 ? `${b.attempt} 번째` : "")}</td></tr>`).join("");
  return `<table class="checks bolts"><caption>볼트별 결과${band}</caption>
    <thead><tr><th scope="col">볼트</th><th scope="col">멈춘 이유</th><th scope="col" class="num">토크</th><th scope="col" class="num">걸린 시간</th>
    <th scope="col" class="num">머리 높이 오차</th><th scope="col" class="num">체결력</th><th scope="col">체결</th><th scope="col" class="num">다시 조임</th></tr></thead>
    <tbody>${body}</tbody></table>`;
}
function stepBlock(name, label, step, n) {
  if (!step) {
    return `<li class="step pending"><div class="step-head"><span class="step-no">${n}</span><b>${esc(label)}</b><span class="state">아직</span></div></li>`;
  }
  const [k, i, t] = step.ok === true ? ["good", "✓", "통과"] : step.ok === false ? ["critical", "✕", "기준 밖"] : ["neutral", "·", "진행 · 참고"];
  const photos = (step.photos || []).map(photoFig).join("");
  const extra = name === "bolts" ? boltTable(step.data) : "";
  return `<li class="step">
    <div class="step-head"><span class="step-no">${n}</span><b>${esc(label)}</b>${badge(k, i, t)}
      ${step.t != null ? `<span class="state">t = ${esc(Number(step.t).toFixed(1))} s</span>` : ""}</div>
    ${step.title ? `<p class="step-title">${esc(step.title)}</p>` : ""}
    ${step.summary ? `<p class="hint">${esc(step.summary)}</p>` : ""}
    <div class="step-body${photos ? " has-photo" : ""}">${photos ? `<div class="photos">${photos}</div>` : ""}
      <div class="step-checks">${checksTable(step.checks)}${extra}</div></div>
  </li>`;
}
function stepsList(d, stage) {
  const st = (d.stages && d.stages[stage]) || { steps: [], photos: [] };
  const byName = new Map((st.steps || []).map((s) => [s.name, s]));
  const known = STEPS[stage].map(([name]) => name);
  const items = STEPS[stage].map(([name, label], k) => stepBlock(name, label, byName.get(name), k + 1));
  (st.steps || []).filter((s) => !known.includes(s.name))
    .forEach((s, k) => items.push(stepBlock(s.name, s.name, s, known.length + k + 1)));
  const loose = (st.photos || []).map(photoFig).join("");
  return `<ol class="steps">${items.join("")}</ol>${loose ? `<div class="photos">${loose}</div>` : ""}`;
}

// 분류 탭에서 넘어온 근거: 적재는 라벨(등급을 정함), 재포장은 게이트 판정 이유와 이상 맵
function labelEvidence(d) {
  const L = d.label || {};
  const pics = [];
  if (L.crop) pics.push(`<figure class="photo">${img(L.crop, "카메라에서 찾아 편 라벨")}<figcaption>게이트 카메라에서 찾아 정면으로 편 라벨</figcaption></figure>`);
  else if (L.read) pics.push(`<figure class="photo">${img(L.read, "라벨 판독 표시")}<figcaption>라벨 판독 표시 그림</figcaption></figure>`);
  if (L.recon) pics.push(`<figure class="photo">${img(L.recon, "판독 결과로 다시 만든 라벨")}<figcaption>판독한 종류 · 일련번호로 다시 만든 라벨</figcaption></figure>`);
  return pics.join("");
}
function gateReasons(d) {
  const v = d.verdict;
  if (!v) return `<p class="hint">게이트 판정 대기</p>`;
  const items = (v.reasons || []).map((r) => `<li>${esc(r)}</li>`).join("");
  return `<div class="badges">${routeBadge(d)}${damageBadge(d)}${labelBadge(d.label)}</div>${items ? `<ul class="reasons">${items}</ul>` : ""}`;
}
function worstViews(d, count) {      // 파손을 정한 배율(형상, 없으면 색)이 큰 장면부터
  const key = (v) => (v.shape_ratio != null ? v.shape_ratio : v.ratio) ?? -1;
  return (d.views || []).filter((v) => v.map || v.capture).sort((a, b) => key(b) - key(a)).slice(0, count);
}
function whySection(d, stage) {
  if (stage === "pallet") {
    const pics = labelEvidence(d);
    return `<section><h3>왜 적재로 왔나 · 어느 팔레트인가</h3>${gateReasons(d)}
      <p class="hint">팔레트 등급은 라벨 판독 종류로 정합니다 (중준위 → Load A, 저준위 → Load B). 읽지 못하면 투입 정보의 등급을 씁니다.</p>
      ${pics ? `<div class="photos">${pics}</div>` : ""}</section>`;
  }
  const views = worstViews(d, 2).map((v) => {
    const shape = v.shape_ratio != null ? `형상 ${ratioText(v.shape_ratio)}${v.shape_flag ? " 파손" : ""} · ` : "";
    const cap = `${viewName(v)} · ${shape}색 ${ratioText(v.ratio)}${v.flag ? " 이상" : ""}`;
    return photoFig({ url: v.map || v.capture, caption: `${v.map ? "이상 맵" : "카메라 원본"}: ${cap}` });
  }).join("");
  return `<section><h3>왜 재포장으로 왔나</h3>${gateReasons(d)}
    <p class="hint">형상(깊이) 배율이 임계값을 넘으면 파손, 형상은 정상이고 색만 넘으면 겉면 오염입니다. 파손 드럼은 우회 터널로 가 오버팩에 담깁니다.</p>
    ${views ? `<div class="photos">${views}</div>` : ""}</section>`;
}

function renderStageFocus(stage) {
  const el = document.getElementById(`focus-${stage}`);
  const d = stageFocus(stage);
  if (!d) { el.innerHTML = `<div class="card empty">${esc(STAGE_EMPTY[stage])}</div>`; return; }
  const L = d.label || {};
  const pinned = S.pins[stage] != null;
  el.innerHTML = `<article class="card">
    <header class="focus-head">
      <div class="ident"><span class="drum-no">#${d.drum}</span>${kindChip(L.found ? L.kind : null)}
        <span class="serial">${esc(L.serial_text || L.serial || "")}</span></div>
      <div class="badges">${stageBadge(d, stage)}</div>
      <div class="controls" role="group" aria-label="보기">
        <button type="button" class="ghost" data-follow="${stage}" aria-pressed="${!pinned}">${pinned ? "최신 드럼 따라가기" : "최신 드럼 따라가는 중"}</button>
        <button type="button" class="ghost" data-goto="classify" data-drum="${d.drum}">분류 탭에서 보기</button>
      </div>
    </header>
    ${whySection(d, stage)}
    <section><h3>${stage === "pallet" ? "적재 단계별 판단 근거" : "재포장 단계별 판단 근거"}</h3>${stepsList(d, stage)}</section>
    ${truthLine(d)}
  </article>`;
}

function stageCard(d, stage, focusId) {
  const st = (d.stages && d.stages[stage]) || null;
  const L = d.label || {};
  let pic = null;
  if (st) {
    const photos = [...(st.photos || []), ...(st.steps || []).flatMap((s) => s.photos || [])];
    pic = photos.find((p) => p.name === "pallet_after") || photos[photos.length - 1] || null;
  }
  const thumb = pic ? img(pic.url, pic.caption || "") : L.recon ? img(L.recon, "다시 만든 라벨") : `<span class="ph">사진 대기</span>`;
  const where = st && st.grade ? `Load ${st.grade}` : "";
  return `<li><button type="button" class="mini" data-stage="${stage}" data-drum="${d.drum}" aria-current="${d.drum === focusId}">
    <div class="mini-top"><b>#${d.drum}</b>${kindChip(L.found ? L.kind : null)}<span class="state">${esc(where)}</span></div>
    <div class="thumb wide">${thumb}</div>
    <div class="mini-badges">${stageBadge(d, stage)}</div>
  </button></li>`;
}
function renderStageList(stage) {
  const focus = stageFocus(stage);
  const drums = stageDrums(stage);
  document.querySelector(`[data-list-count="${stage}"]`).textContent = `${drums.length}`;
  document.getElementById(`list-${stage}`).innerHTML = drums.length
    ? drums.map((d) => stageCard(d, stage, focus ? focus.drum : null)).join("") : `<li class="lane-empty">없음</li>`;
}

function tile(label, value, sub = "") {
  return `<div class="tile"><div class="label">${esc(label)}</div><div class="value">${esc(value)}</div>${sub ? `<div class="sub">${esc(sub)}</div>` : ""}</div>`;
}
function renderStageTiles(stage) {
  const s = S.summary || {};
  if (stage === "pallet") {
    const p = s.pallet || { grades: {} };
    const ex = (S.yard || {}).exchanges || {};
    document.getElementById("tiles-pallet").innerHTML = [
      tile("직진 (로봇 픽업)", (s.routes || {}).straight || 0, "게이트 판정"),
      tile("팔레트에 올림", p.on || 0, `Load A ${(p.grades || {}).A || 0} · Load B ${(p.grades || {}).B || 0}`),
      tile("ARM #1 작업 중", p.working || 0),
      tile("잡지 못함 · 놓지 못함", p.failed || 0),
      tile("팔레트 교체", (ex.A || 0) + (ex.B || 0), (S.yard || {}).forklift ? "Forklift C" : "대역"),
      tile("저장 구역 보관", p.stored || 0, "드럼 수"),
    ].join("");
  } else {
    const r = s.repack || {};
    document.getElementById("tiles-repack").innerHTML = [
      tile("우회 (재포장)", (s.routes || {}).divert || 0, "게이트 판정"),
      tile("받침에 도착", r.arrived || 0),
      tile("오버팩에 넣음", r.packed || 0, `대역 ${r.stand_in || 0}`),
      tile("볼트 체결 완료", r.sealed || 0),
      tile("체결 문제", r.problem || 0),
    ].join("");
  }
}

function renderYard() {               // Load A · B 팔레트의 자리 (2 x 2) 와 저장 구역에 둔 팔레트
  const y = S.yard || {};
  const occ = y.occupancy || {};
  const slots = y.slots || 4;
  const pallet = (g) => {
    const cells = [];
    for (let s = 0; s < slots; s += 1) {
      const idx = (occ[g] || {})[String(s)];
      cells.push(idx != null
        ? `<button type="button" class="slot full" data-stage="pallet" data-drum="${idx}" title="자리 ${s}: 드럼 #${idx}"><span class="slot-no">${s}</span>#${idx}</button>`
        : `<div class="slot"><span class="slot-no">${s}</span>빈 자리</div>`);
    }
    const n = Object.keys(occ[g] || {}).length;
    return `<div class="pallet"><h3><span class="kdot k-${g === "A" ? "intermediate" : "low"}" aria-hidden="true"></span>Load ${g}
      <span class="muted">${g === "A" ? "중준위" : "저준위"} · ${n}/${slots} · 교체 ${(y.exchanges || {})[g] || 0} 번</span></h3>
      <div class="slots">${cells.join("")}</div></div>`;
  };
  const stored = (y.storage || []).slice().reverse().map((p) => `<li>저장 구역 ${esc(p.zone)} 칸 ${esc(p.slot)}: ${
    (p.drums || []).map((i) => `<button type="button" class="link" data-stage="pallet" data-drum="${i}">#${i}</button>`).join(" ")}</li>`).join("");
  document.getElementById("yard").innerHTML = `<div class="pallets">${pallet("A")}${pallet("B")}</div>
    <div class="storage"><h3>저장 구역에 둔 팔레트</h3>${stored ? `<ul>${stored}</ul>` : `<p class="hint">아직 없음</p>`}
    <p class="hint">자리 번호는 ARM #1 이 채우는 순서의 번호입니다 (J1 회전이 큰 자리부터).</p></div>`;
}

function stageLink(d) {               // 분류 탭의 게이트 판정에서 다음 공정으로
  const go = (stage, text) => `<button type="button" class="ghost" data-goto="${stage}" data-drum="${d.drum}">${text}</button>`;
  if (inStage(d, "pallet")) return `<p class="hint">${go("pallet", "적재 단계 보기 →")}</p>`;
  if (inStage(d, "repack")) return `<p class="hint">${go("repack", "재포장 단계 보기 →")}</p>`;
  return "";
}

function renderTabs() {
  const counts = { classify: S.drums.size, pallet: stageDrums("pallet").length, repack: stageDrums("repack").length };
  for (const tab of TABS) {
    const button = document.getElementById(`tab-${tab}`);
    button.setAttribute("aria-selected", String(S.tab === tab));
    button.tabIndex = S.tab === tab ? 0 : -1;
    button.querySelector(".count").textContent = `${counts[tab]}`;
    document.getElementById(`panel-${tab}`).hidden = S.tab !== tab;
  }
}
function setTab(tab) {
  if (!TABS.includes(tab)) tab = "classify";
  S.tab = tab;
  if (location.hash !== `#${tab}`) history.replaceState(null, "", `#${tab}`);
  render();
}

let pending = false;
function render() {                 // 보고 있는 탭만 다시 그립니다
  if (pending) return;
  pending = true;
  requestAnimationFrame(() => {
    pending = false;
    renderConn();
    renderTabs();
    if (S.tab === "classify") {
      renderTiles();
      renderFocus();
      renderLanes();
      renderTable();
    } else {
      renderStageTiles(S.tab);
      if (S.tab === "pallet") renderYard();
      renderStageFocus(S.tab);
      renderStageList(S.tab);
    }
  });
}

// ------------------------------------------------------------------ 실시간 영상
const liveFigs = new Map();
function updateLive(frame) {
  S.live.set(frame.camera, frame);
  const section = document.getElementById("live");
  section.hidden = false;
  let fig = liveFigs.get(frame.camera);
  if (!fig) {
    const el = document.createElement("figure");
    el.innerHTML = `<img alt="${esc(CAMERA[frame.camera] || frame.camera)} 실시간 영상"><figcaption><span>${esc(CAMERA[frame.camera] || frame.camera)}</span><span class="t"></span></figcaption>`;
    document.getElementById("live-grid").appendChild(el);
    fig = { el, img: el.querySelector("img"), time: el.querySelector(".t"), loading: false, next: null };
    fig.img.addEventListener("load", () => { fig.loading = false; if (fig.next) { const n = fig.next; fig.next = null; load(fig, n); } });
    fig.img.addEventListener("error", () => { fig.loading = false; });
    liveFigs.set(frame.camera, fig);
  }
  if (frame.sim_time != null) fig.time.textContent = `t = ${Number(frame.sim_time).toFixed(1)} s`;
  if (fig.loading) fig.next = frame.url;        // 앞 프레임을 받는 중이면 가장 최근 것만 기억
  else load(fig, frame.url);
}
function load(fig, url) { fig.loading = true; fig.img.src = monitorUrl(url); }

// ------------------------------------------------------------------ 이벤트
function connect() {
  const es = new EventSource(monitorUrl("/events"));
  es.addEventListener("open", () => { S.sse = "open"; render(); });
  es.addEventListener("error", () => { S.sse = "error"; render(); });   // 브라우저가 알아서 다시 연결합니다
  es.addEventListener("state", (e) => {
    const st = JSON.parse(e.data);
    S.sse = "open";
    S.drums = new Map(st.drums.map((d) => [d.drum, d]));
    S.summary = st.summary; S.run = st.run; S.feed = st.feed; S.rendererError = st.renderer_error; S.yard = st.yard || null;
    (st.live || []).forEach(updateLive);
    if (S.pinned != null && !S.drums.has(S.pinned)) S.pinned = null;
    for (const stage of Object.keys(S.pins)) if (S.pins[stage] != null && !S.drums.has(S.pins[stage])) S.pins[stage] = null;
    render();
  });
  es.addEventListener("drum", (e) => { const d = JSON.parse(e.data); S.drums.set(d.drum, d); render(); });
  es.addEventListener("drop", (e) => {
    for (const i of JSON.parse(e.data).drums) {
      S.drums.delete(i);
      if (S.pinned === i) S.pinned = null;
      for (const stage of Object.keys(S.pins)) if (S.pins[stage] === i) S.pins[stage] = null;
    }
    render();
  });
  es.addEventListener("yard", (e) => { S.yard = JSON.parse(e.data); render(); });
  es.addEventListener("summary", (e) => { S.summary = JSON.parse(e.data); render(); });
  es.addEventListener("feed", (e) => { S.feed = JSON.parse(e.data); render(); });
  es.addEventListener("live", (e) => updateLive(JSON.parse(e.data)));
}

document.addEventListener("click", (e) => {
  const tab = e.target.closest(".tab[data-tab]");
  if (tab) { setTab(tab.dataset.tab); return; }
  const goto = e.target.closest("[data-goto]");
  if (goto) {
    const drum = Number(goto.dataset.drum);
    if (goto.dataset.goto === "classify") S.pinned = drum; else S.pins[goto.dataset.goto] = drum;
    setTab(goto.dataset.goto);
    window.scrollTo({ top: 0, behavior: "smooth" });
    return;
  }
  const follow = e.target.closest("[data-follow]");
  if (follow) { S.pins[follow.dataset.follow] = null; render(); return; }
  const pick = e.target.closest("[data-stage][data-drum]");
  if (pick) {
    S.pins[pick.dataset.stage] = Number(pick.dataset.drum);
    render();
    window.scrollTo({ top: 0, behavior: "smooth" });
    return;
  }
  const mode = e.target.closest("[data-mode]");
  if (mode) { S.mode = mode.dataset.mode; render(); return; }
  if (e.target.closest("#follow")) { S.pinned = null; render(); return; }
  const mini = e.target.closest(".mini");
  if (mini) { S.pinned = Number(mini.dataset.drum); render(); window.scrollTo({ top: 0, behavior: "smooth" }); }
});

const THEME_KEY = "intake-monitor-theme";
function stored(value) {          // 저장소를 못 쓰는 브라우저(사생활 보호 모드 등)에서도 화면은 돌아가게
  try {
    if (value === undefined) return localStorage.getItem(THEME_KEY);
    localStorage.setItem(THEME_KEY, value);
  } catch (err) { /* 기억만 못 함 */ }
  return null;
}
function applyTheme(theme) {
  if (theme) document.documentElement.dataset.theme = theme;
  else delete document.documentElement.dataset.theme;
}
const savedTheme = stored();
if (savedTheme === "light" || savedTheme === "dark") applyTheme(savedTheme);
document.getElementById("theme").addEventListener("click", () => {
  const dark = document.documentElement.dataset.theme
    ? document.documentElement.dataset.theme === "dark" : matchMedia("(prefers-color-scheme: dark)").matches;
  const next = dark ? "light" : "dark";
  stored(next);
  applyTheme(next);
});

document.querySelector(".tabs").addEventListener("keydown", (e) => {     // 탭 사이를 화살표로
  if (e.key !== "ArrowRight" && e.key !== "ArrowLeft") return;
  const next = TABS[(TABS.indexOf(S.tab) + (e.key === "ArrowRight" ? 1 : TABS.length - 1)) % TABS.length];
  setTab(next);
  document.getElementById(`tab-${next}`).focus();
});
window.addEventListener("hashchange", () => setTab(location.hash.slice(1)));
S.tab = TABS.includes(location.hash.slice(1)) ? location.hash.slice(1) : "classify";
render();
connect();
