/* 생애주기 지식그래프(Cytoscape.js) + 환각 방지 LLM Wiki 뷰어(marked.js)
 * - 브라우저 측 렌더링이라 Isaac Sim GPU 부하 0%
 * - 외부 CDN(Cytoscape.js / marked.js)이 막힌 오프라인/LAN 시연 환경에서도
 *   내장 SVG 그래프 + 안전 마크다운 렌더러로 즉시 폴백합니다.
 */
(function () {
  "use strict";

  const root = document.getElementById("wiki-graph-root");
  if (!root) return;

  function escHtml(s) {
    return String(s ?? "")
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function injectStyles() {
    if (document.getElementById("patrol-wiki-style")) return;
    const style = document.createElement("style");
    style.id = "patrol-wiki-style";
    style.textContent = `
      .wiki-bar { display:flex; flex-wrap:wrap; gap:8px; align-items:center; justify-content:space-between; margin-bottom:10px; }
      .wiki-kpis { display:grid; grid-template-columns:repeat(4,1fr); gap:8px; margin-bottom:12px; }
      .wiki-kpi { background:#fff; border:1px solid var(--line); padding:8px 10px; }
      .wiki-kpi .k-num { font-size:20px; font-weight:800; line-height:1.2; }
      .wiki-kpi .k-lbl { font-size:12px; color:var(--muted); }
      .wiki-kpi.alarm .k-num { color:var(--alarm); }
      .wiki-layout { display:grid; grid-template-columns:1.15fr 1fr; gap:16px; align-items:start; }
      #cy-graph-box { width:100%; height:440px; background:#fff; border:1px solid var(--line); position:relative; overflow:hidden; }
      .wiki-pane { background:#fff; border:1px solid var(--line); padding:14px; min-height:440px; max-height:560px; overflow:auto; }
      .wiki-md h1 { font-size:19px; margin:0 0 8px; }
      .wiki-md h2 { font-size:15px; margin:14px 0 6px; border-bottom:1px solid var(--line); padding-bottom:3px; }
      .wiki-md blockquote { margin:6px 0 10px; padding:6px 10px; border-left:3px solid var(--ink); background:#F1F4F6; font-size:13px; color:var(--muted); }
      .wiki-md table { width:100%; border-collapse:collapse; font-size:13px; margin:6px 0 10px; }
      .wiki-md th, .wiki-md td { border:1px solid var(--line); padding:5px 7px; text-align:left; }
      .wiki-md th { background:#F4F6F7; }
      .wiki-md code { background:#EEF2F4; padding:1px 4px; font-size:12px; }
      .wikilink-btn { border:1px solid #164C8C; background:#EDF4FC; color:#164C8C; padding:1px 6px; font-size:12px; font-weight:700; cursor:pointer; border-radius:2px; }
      .wikilink-btn:hover { background:#164C8C; color:#fff; }
      .wiki-thumbs { display:flex; flex-wrap:wrap; gap:8px; margin-top:10px; }
      .wiki-thumbs img { width:150px; height:94px; object-fit:cover; border:1px solid var(--line); display:block; }
      .wiki-search-box { display:flex; gap:6px; align-items:center; margin-bottom:10px; }
      .wiki-search-box input { flex:1; padding:6px 8px; border:1px solid var(--line); font-size:13px; }
      .wiki-search-hits { border:1px solid var(--line); background:#F9FBFD; padding:8px; margin-bottom:10px; max-height:180px; overflow:auto; font-size:12px; }
      .wiki-hit-item { padding:4px 6px; border-bottom:1px solid #E5EAEE; cursor:pointer; }
      .wiki-hit-item:hover { background:#EDF4FC; }
      @media (max-width: 960px) { .wiki-layout { grid-template-columns:1fr; } .wiki-kpis { grid-template-columns:repeat(2,1fr); } }
    `;
    document.head.appendChild(style);
  }

  function loadScriptOnce(src) {
    return new Promise((resolve) => {
      const s = document.createElement("script");
      s.src = src;
      s.async = true;
      s.onload = () => resolve(true);
      s.onerror = () => resolve(false);
      document.head.appendChild(s);
    });
  }

  function renderMarkdownSafe(md) {
    let html = "";
    if (window.marked && typeof window.marked.parse === "function") {
      html = window.marked.parse(String(md || ""));
    } else {
      // 오프라인 경량 마크다운 폴백
      const lines = String(md || "").split("\n");
      const out = [];
      let inTable = false;
      for (const raw of lines) {
        const line = raw.trimEnd();
        if (line.startsWith("|") && line.endsWith("|")) {
          if (/^\|[\s-:|]+\|$/.test(line)) continue;
          const cells = line.slice(1, -1).split("|").map((c) => escHtml(c.trim()));
          if (!inTable) {
            out.push("<table><thead><tr>" + cells.map((c) => `<th>${c}</th>`).join("") + "</tr></thead><tbody>");
            inTable = true;
          } else {
            out.push("<tr>" + cells.map((c) => `<td>${c}</td>`).join("") + "</tr>");
          }
          continue;
        }
        if (inTable) { out.push("</tbody></table>"); inTable = false; }
        if (line.startsWith("# ")) out.push(`<h1>${escHtml(line.slice(2))}</h1>`);
        else if (line.startsWith("## ")) out.push(`<h2>${escHtml(line.slice(3))}</h2>`);
        else if (line.startsWith("> ")) out.push(`<blockquote>${escHtml(line.slice(2))}</blockquote>`);
        else if (line.startsWith("- ") || line.startsWith("  - ")) out.push(`<div>• ${escHtml(line.replace(/^\s*-\s*/, ""))}</div>`);
        else if (line) out.push(`<p style="margin:6px 0;">${escHtml(line)}</p>`);
      }
      if (inTable) out.push("</tbody></table>");
      html = out.join("\n")
        .replace(/\*\*([^*]+)\*\*/g, "<strong>$1</strong>")
        .replace(/`([^`]+)`/g, "<code>$1</code>");
    }
    // [[wikilink]] -> 클릭 가능한 위키 버튼으로 치환
    return html.replace(/\[\[([^\]]+)\]\]/g, (_, target) => {
      const clean = String(target).trim();
      const kind = /^20\d{8}$/.test(clean) ? "drum" : "zone";
      return `<button type="button" class="wikilink-btn" data-wkind="${kind}" data-wkey="${escHtml(clean)}">${escHtml(clean)}</button>`;
    });
  }

  let cyInstance = null;
  let lastLifecycle = null;
  let filterOnlyIncidents = false;

  function buildShell() {
    root.innerHTML = `
      <div class="wiki-bar">
        <div class="tools" style="margin:0;">
          <button type="button" id="wiki-filter-all" class="on">전체 그래프</button>
          <button type="button" id="wiki-filter-inc">모순 · 경보 중심</button>
          <button type="button" id="wiki-open-index">인덱스 위키</button>
        </div>
        <div class="tools" style="margin:0;">
          <button type="button" id="wiki-compile-offline">위키 컴파일 (오프라인)</button>
          <button type="button" id="wiki-compile-llm">LLM Wiki 컴파일</button>
          <span id="wiki-status-msg" class="meta" style="margin:0;"></span>
        </div>
      </div>
      <div class="wiki-search-box">
        <input type="search" id="wiki-fts-input" placeholder="FTS5 위키 전문 검색 (예: GRADE_MISMATCH, 2026100011, 상승)">
        <button type="button" id="wiki-fts-btn">위키 검색</button>
        <button type="button" id="wiki-fts-clear" style="display:none;">닫기</button>
      </div>
      <div id="wiki-fts-results" class="wiki-search-hits" style="display:none;"></div>
      <div class="wiki-kpis" id="wiki-kpis"></div>
      <div class="wiki-layout">
        <div>
          <div id="cy-graph-box"><div class="meta" style="padding:16px;">지식그래프 불러오는 중...</div></div>
          <div class="meta" style="margin-top:6px;">노드 클릭 시 오른쪽에 해당 드럼·구역 위키와 증거 사진이 표시됩니다.</div>
        </div>
        <div class="wiki-pane">
          <div id="wiki-md-view" class="wiki-md"><div class="meta">위키 문서를 불러오는 중...</div></div>
          <div id="wiki-photo-strip" class="wiki-thumbs"></div>
        </div>
      </div>
    `;

    document.getElementById("wiki-filter-all").addEventListener("click", () => {
      filterOnlyIncidents = false;
      document.getElementById("wiki-filter-all").classList.add("on");
      document.getElementById("wiki-filter-inc").classList.remove("on");
      if (lastLifecycle) renderGraph(lastLifecycle.graph_elements);
    });
    document.getElementById("wiki-filter-inc").addEventListener("click", () => {
      filterOnlyIncidents = true;
      document.getElementById("wiki-filter-inc").classList.add("on");
      document.getElementById("wiki-filter-all").classList.remove("on");
      if (lastLifecycle) renderGraph(lastLifecycle.graph_elements);
    });
    document.getElementById("wiki-open-index").addEventListener("click", () => openWikiPage("index", "index"));
    document.getElementById("wiki-compile-offline").addEventListener("click", () => triggerCompile(false));
    document.getElementById("wiki-compile-llm").addEventListener("click", () => triggerCompile(true));
    document.getElementById("wiki-fts-btn").addEventListener("click", runWikiSearch);
    document.getElementById("wiki-fts-input").addEventListener("keydown", (e) => {
      if (e.key === "Enter") runWikiSearch();
    });
    document.getElementById("wiki-fts-clear").addEventListener("click", () => {
      document.getElementById("wiki-fts-results").style.display = "none";
      document.getElementById("wiki-fts-clear").style.display = "none";
    });
    document.getElementById("wiki-fts-results").addEventListener("click", (e) => {
      const item = e.target.closest(".wiki-hit-item");
      if (!item) return;
      openWikiPage(item.dataset.wkind, item.dataset.wkey);
    });
    document.getElementById("wiki-md-view").addEventListener("click", (e) => {
      const btn = e.target.closest(".wikilink-btn");
      if (!btn) return;
      openWikiPage(btn.dataset.wkind, btn.dataset.wkey);
    });
  }

  function filterElements(el) {
    if (!filterOnlyIncidents) return el;
    const keepIds = new Set();
    for (const n of el.nodes || []) {
      if (n.data.kind === "incident" || n.data.status === "ALARM" || n.data.status === "WARN") {
        keepIds.add(n.data.id);
      }
    }
    const edges = (el.edges || []).filter((e) => keepIds.has(e.data.source) || keepIds.has(e.data.target));
    for (const e of edges) {
      keepIds.add(e.data.source);
      keepIds.add(e.data.target);
    }
    const nodes = (el.nodes || []).filter((n) => keepIds.has(n.data.id));
    return { nodes: nodes.length ? nodes : el.nodes, edges: nodes.length ? edges : el.edges };
  }

  function renderSvgFallback(container, elements) {
    const nodes = elements.nodes || [];
    const edges = elements.edges || [];
    if (!nodes.length) {
      container.innerHTML = `<div class="meta" style="padding:16px;">표시할 노드가 없습니다.</div>`;
      return;
    }
    const W = container.clientWidth || 620;
    const H = 430;
    const groups = { zone: [], viewpoint: [], drum: [], incident: [] };
    for (const n of nodes) (groups[n.data.kind] || groups.drum).push(n);
    const cols = ["zone", "viewpoint", "drum", "incident"];
    const pos = {};
    cols.forEach((col, ci) => {
      const list = groups[col];
      const x = Math.round(((ci + 0.5) / cols.length) * (W - 40) + 20);
      list.forEach((n, i) => {
        const y = Math.round(((i + 0.5) / Math.max(list.length, 1)) * (H - 40) + 20);
        pos[n.data.id] = { x, y };
      });
    });
    const colorOf = (d) =>
      d.kind === "incident" ? "#B3261E" :
      d.status === "ALARM" ? "#C62828" :
      d.status === "WARN" ? "#B7791F" :
      d.kind === "zone" ? "#1E2A32" :
      d.kind === "viewpoint" ? "#3B5978" : "#2E7D4F";

    const edgeSvg = edges.map((e) => {
      const a = pos[e.data.source], b = pos[e.data.target];
      if (!a || !b) return "";
      const stroke = e.data.severity === "HIGH" ? "#B3261E" : "#B4BEC4";
      return `<line x1="${a.x}" y1="${a.y}" x2="${b.x}" y2="${b.y}" stroke="${stroke}" stroke-width="1.2" opacity="0.75"/>`;
    }).join("");

    const nodeSvg = nodes.map((n) => {
      const p = pos[n.data.id];
      if (!p) return "";
      const d = n.data;
      const r = d.kind === "incident" ? 11 : d.kind === "zone" ? 13 : 8;
      return `<g class="svg-kg-node" style="cursor:pointer" data-wkind="${escHtml(d.wiki_kind || "")}" data-wkey="${escHtml(d.wiki_key || "")}">
        <circle cx="${p.x}" cy="${p.y}" r="${r}" fill="${colorOf(d)}" stroke="#fff" stroke-width="1.5"/>
        <text x="${p.x}" y="${p.y + r + 11}" text-anchor="middle" font-size="10" fill="#1E2A32">${escHtml(d.label)}</text>
      </g>`;
    }).join("");

    container.innerHTML = `<svg width="100%" height="${H}" viewBox="0 0 ${W} ${H}">${edgeSvg}${nodeSvg}</svg>`;
    container.querySelectorAll(".svg-kg-node").forEach((g) => {
      g.addEventListener("click", () => {
        if (g.dataset.wkind && g.dataset.wkey) openWikiPage(g.dataset.wkind, g.dataset.wkey);
      });
    });
  }

  function renderGraph(rawElements) {
    const container = document.getElementById("cy-graph-box");
    const elements = filterElements(rawElements || { nodes: [], edges: [] });
    if (!window.cytoscape) {
      renderSvgFallback(container, elements);
      return;
    }
    if (cyInstance) {
      cyInstance.destroy();
      cyInstance = null;
    }
    container.innerHTML = "";
    cyInstance = window.cytoscape({
      container,
      elements: [...(elements.nodes || []), ...(elements.edges || [])],
      style: [
        {
          selector: "node",
          style: {
            label: "data(label)",
            "font-size": "10px",
            color: "#1E2A32",
            "text-valign": "bottom",
            "text-margin-y": 4,
            "background-color": "#2E7D4F",
            width: 22,
            height: 22,
          },
        },
        { selector: 'node[kind="zone"]', style: { "background-color": "#1E2A32", shape: "round-rectangle", width: 34, height: 24, "font-weight": "bold" } },
        { selector: 'node[kind="viewpoint"]', style: { "background-color": "#3B5978", shape: "diamond", width: 26, height: 26 } },
        { selector: 'node[status="ALARM"]', style: { "background-color": "#B3261E", "border-width": 3, "border-color": "#FDECEC" } },
        { selector: 'node[status="WARN"]', style: { "background-color": "#B7791F" } },
        { selector: 'node[kind="incident"]', style: { "background-color": "#B3261E", shape: "triangle", width: 30, height: 30, "font-weight": "bold" } },
        { selector: "edge", style: { width: 1.5, "line-color": "#AEB8BE", "target-arrow-shape": "triangle", "target-arrow-color": "#AEB8BE", "curve-style": "bezier" } },
        { selector: 'edge[severity="HIGH"]', style: { width: 2.5, "line-color": "#B3261E", "target-arrow-color": "#B3261E" } },
      ],
      layout: { name: "cose", animate: false, padding: 24, idealEdgeLength: 75 },
    });
    cyInstance.on("tap", "node", (evt) => {
      const d = evt.target.data();
      if (d.wiki_kind && d.wiki_key) openWikiPage(d.wiki_kind, d.wiki_key);
    });
  }

  function renderKpis(m) {
    const box = document.getElementById("wiki-kpis");
    const gtLabeled = m.ground_truth_labeled ?? 0;
    const gtMatched = m.ground_truth_matched ?? 0;
    const gtUnlabeled = m.ground_truth_unlabeled ?? 0;
    const gtPct = gtLabeled > 0 ? `${Math.round((gtMatched / gtLabeled) * 100)}%` : "-";
    const gtMain = gtLabeled > 0 ? `${gtMatched}/${gtLabeled} (${gtPct})` : "라벨 없음";
    const gtSub = gtUnlabeled > 0
      ? `추측 vs 정답 일치 (미기록 ${gtUnlabeled}건)`
      : "추측 vs 정답 일치";
    box.innerHTML = `
      <div class="wiki-kpi"><div class="k-num">${m.total_drums ?? 0}</div><div class="k-lbl">전체 드럼 (순찰 ${m.patrolled_drums ?? 0})</div></div>
      <div class="wiki-kpi ${(m.total_contradictions || 0) > 0 ? "alarm" : ""}"><div class="k-num">${m.total_contradictions ?? 0}</div><div class="k-lbl">공정 간 모순 (HIGH ${m.high_severity_count ?? 0})</div></div>
      <div class="wiki-kpi"><div class="k-num">${m.recheck_resolved ?? 0}/${m.recheck_opened ?? 0}</div><div class="k-lbl">재점검(RECHECK) 자동 해소</div></div>
      <div class="wiki-kpi"><div class="k-num">${m.in_progress_holds ?? 0}</div><div class="k-lbl">이송 중 보류(HOLD) 분리</div></div>
      <div class="wiki-kpi"><div class="k-num">${gtMain}</div><div class="k-lbl">${gtSub}</div></div>
    `;
  }

  async function openWikiPage(kind, key) {
    const view = document.getElementById("wiki-md-view");
    const strip = document.getElementById("wiki-photo-strip");
    view.innerHTML = `<div class="meta">${escHtml(kind)}/${escHtml(key)} 불러오는 중...</div>`;
    strip.innerHTML = "";
    try {
      const r = await fetch(`/api/patrol/wiki/${encodeURIComponent(kind)}/${encodeURIComponent(key)}`);
      const data = await r.json();
      if (!data.ok) {
        view.innerHTML = `<div class="meta" style="color:var(--alarm)">${escHtml(data.message || "불러오기 실패")}</div>`;
        return;
      }
      view.innerHTML = renderMarkdownSafe(data.markdown);
      strip.innerHTML = (data.photo_refs || []).map((p) =>
        `<a href="${escHtml(p.url)}" target="_blank"><img src="${escHtml(p.url)}" alt="${escHtml(p.name)}"><div class="meta">${escHtml(p.name)}</div></a>`
      ).join("");
    } catch (e) {
      view.innerHTML = `<div class="meta" style="color:var(--alarm)">위키 요청 실패</div>`;
    }
  }

  async function triggerCompile(useLlm) {
    const msg = document.getElementById("wiki-status-msg");
    msg.textContent = useLlm ? "LLM Wiki 컴파일 중..." : "오프라인 위키 컴파일 중...";
    try {
      const r = await fetch("/api/patrol/wiki/compile", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ use_llm: useLlm, write_disk: true }),
      });
      const data = await r.json();
      msg.textContent = data.ok ? `완료 (${data.mode}, 드럼 ${data.drum_count}건)` : "컴파일 실패";
      await refreshLifecycle(false);
    } catch (e) {
      msg.textContent = "컴파일 요청 오류";
    }
  }

  async function runWikiSearch() {
    const inp = document.getElementById("wiki-fts-input");
    const box = document.getElementById("wiki-fts-results");
    const clr = document.getElementById("wiki-fts-clear");
    const q = (inp && inp.value || "").trim();
    if (!q) {
      box.style.display = "none";
      clr.style.display = "none";
      return;
    }
    box.style.display = "block";
    clr.style.display = "inline-block";
    box.innerHTML = `<div class="meta">FTS5 검색 중...</div>`;
    try {
      const r = await fetch(`/api/patrol/wiki/search?q=${encodeURIComponent(q)}&limit=15`);
      const data = await r.json();
      if (!data.ok || !data.results || !data.results.length) {
        box.innerHTML = `<div class="meta">검색 결과가 없습니다: ${escHtml(q)}</div>`;
        return;
      }
      box.innerHTML = data.results.map((h) => `
        <div class="wiki-hit-item" data-wkind="${escHtml(h.kind)}" data-wkey="${escHtml(h.key)}">
          <strong>[${escHtml(h.kind)}] ${escHtml(h.key)}</strong>
          <span class="meta">(${escHtml(h.status || "-")}, run=${escHtml(h.run_id || "-")})</span>
          <div>${escHtml(h.snippet || h.contradictions || "")}</div>
        </div>
      `).join("");
    } catch (e) {
      box.innerHTML = `<div class="meta" style="color:var(--alarm)">FTS5 검색 요청 오류</div>`;
    }
  }

  async function refreshLifecycle(force) {
    try {
      const r = await fetch(`/api/patrol/lifecycle${force ? "?refresh=1" : ""}`);
      const data = await r.json();
      if (!data.ok) return;
      lastLifecycle = data;
      renderKpis(data.metrics || {});
      renderGraph(data.graph_elements || { nodes: [], edges: [] });
    } catch (e) {
      const box = document.getElementById("cy-graph-box");
      if (box) box.innerHTML = `<div class="meta" style="padding:16px;color:var(--alarm)">생애주기 그래프를 불러오지 못했습니다.</div>`;
    }
  }

  async function init() {
    injectStyles();
    buildShell();
    // 외부 CDN 이 되면 Cytoscape.js / marked.js 로드, 안 되면 즉시 오프라인 폴백
    await Promise.all([
      loadScriptOnce("https://unpkg.com/cytoscape@3.30.2/dist/cytoscape.min.js"),
      loadScriptOnce("https://cdn.jsdelivr.net/npm/marked@12.0.2/marked.min.js"),
    ]);
    await refreshLifecycle(true);
    await openWikiPage("index", "index");
  }

  init();
})();
