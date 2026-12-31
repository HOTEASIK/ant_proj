let me, mode = null, materials = [], zones = [], robots = [], workers = [], loading = null, lastRows = "";

const nameOf = (list, id) => list.find((x) => x.id === id)?.name ?? "-";
const cell = (...children) => el("td", {}, ...children);
const row = (...cells) => el("tr", {}, ...cells.map((c) => (c instanceof Node && c.tagName === "TD" ? c : cell(c))));

// ---------- 1초마다 오는 값 ----------
function onLive(data) {
  const first = !mode && data.mode;
  ({ mode, robots, materials } = data);
  applyMode(mode);
  $("#session").textContent = mode ? `${mode.session_id} 세션` : "아직 모드를 정하지 않았습니다";
  $("#mode-now").textContent = mode ? `현재: ${mode.mode} 모드` : "모드를 선택하세요";
  for (const b of document.querySelectorAll("[data-mode]")) {
    const current = b.dataset.mode === mode?.mode && !(mode.mode === "낮" && mode.session_id !== today());
    b.classList.toggle("current", current);
    b.disabled = current;
  }
  if (first && !$("#filter").session_id.value) {
    fillDays(mode.session_id);
    refreshDeliveries();
  }
  showRobots();
  drawRobots(robots);
  showCameras();
  $("#materials").replaceChildren(...materials.map((m) => row(m.name,
    el("td", { className: m.available_qty === 0 ? "low" : "" }, String(m.available_qty)), String(m.total_qty),
    m.property?.mass_kg ? `${m.property.mass_kg}kg` : "미입력", m.robot_count ? `${m.robot_count}대` : "미정")));
  fillSelect($("#refill-form").material_id, materialOptions(materials));
  updateRefill();
}
const today = () => new Intl.DateTimeFormat("sv-SE", { timeZone: "Asia/Seoul" }).format(new Date());

let robotKey = "";
// 로봇 상태 표와 비상정지 버튼
function showRobots() {
  const stopped = robots.filter((r) => r.emergency_stop);
  // 모두 멈췄을 때만 같은 자리를 해제 버튼으로 바꾼다. 한 대라도 움직일 수 있으면 비상정지를 남겨 둔다
  const all = robots.length > 0 && stopped.length === robots.length;
  $("#stop").hidden = all;
  $("#release").hidden = !all;
  $("#stop-note").textContent = [stopped.length ? `${stopped.map((r) => r.name).join(", ")} 정지 중` : "", CONFIG.robotConnected ? "" : NOT_CONNECTED].filter(Boolean).join("\n");
  // 버튼은 상태가 바뀔 때만 다시 만들어서, 누르는 순간 사라지지 않게 한다
  const key = JSON.stringify(robots.map((r) => [r.name, r.emergency_stop]));
  if (key !== robotKey) {
    robotKey = key;
    $("#robots").replaceChildren(...robots.map((r) => row(r.name, "", "", "", "", el("button", {
      className: r.emergency_stop ? "small" : "small stop",
      onclick: (e) => (r.emergency_stop ? releaseRobots(e.target, me.name, r.name) : stopRobots(e.target, me.name, r.name)),
    }, r.emergency_stop ? "해제" : "정지"))));
  }
  robots.forEach((r, i) => {
    const td = $("#robots").rows[i].cells;
    td[1].replaceChildren(r.emergency_stop ? el("span", { className: "badge bad" }, "비상정지") : badge(r.state));
    td[2].textContent = `${Math.round(r.battery)}%`;
    td[3].textContent = r.pos_x === null ? "수신 전" : `${r.pos_x.toFixed(1)}, ${r.pos_y.toFixed(1)}`;
    td[4].textContent = ago(r.updated_at) + (isOld(r) ? " · 연결 끊김" : "");
    td[4].className = isOld(r) ? "low" : "";
  });
}

// ---------- 로봇 카메라 ----------
// 로봇마다 칸을 하나씩 만들고, 사진이 올 때마다 바꿔 끼운다
const cameras = new Map();  // 로봇 이름 → 도킹 여부를 쓰는 칸
function showCameras() {
  for (const { name, docked } of robots) {
    if (cameras.has(name)) {
      showDock(cameras.get(name), docked);
      continue;
    }
    const dock = el("span");
    cameras.set(name, dock);
    showDock(dock, docked);
    const image = el("img", { alt: `${name} 카메라`, hidden: true }), note = el("p", {}, "카메라 연결 중");
    $("#cameras").append(el("figure", {}, el("div", { className: "camera" }, image, note), el("figcaption", {}, name, dock)));
    const lost = (message) => { image.hidden = true; note.hidden = false; note.textContent = message; };
    image.onload = () => { URL.revokeObjectURL(image.src); image.hidden = false; note.hidden = true; };
    watchCamera(name, (picture) => (image.src = URL.createObjectURL(picture)), lost);
  }
}

// 카메라 아래 로봇 이름 옆의 도킹/언도킹 표시
function showDock(box, docked) {
  box.textContent = docked === null ? "도킹 상태 수신 전" : docked ? "도킹" : "언도킹";
  box.className = "badge" + (docked === null ? "" : docked ? " good" : " move");
}

// ---------- 보충 신청 ----------
// 신청 버튼은 밤 모드이고 보낼 수 있는 자재일 때만 켠다
function updateRefill() {
  const form = $("#refill-form");
  let ready = showLimit(form, materials, $("#refill-hint"));
  if (mode?.mode !== "밤") {
    $("#refill-hint").textContent = "밤 모드에서만 신청할 수 있습니다";
    ready = false;
  }
  form.querySelector("button").disabled = !ready || form.dataset.sending === "1";
}

// ---------- 배송 기록 ----------
// 배송 상태에 맞는 버튼만 만든다
function actions(d) {
  const url = `/deliveries/${d.id}`, box = el("div", { className: "row" });
  const add = (text, onclick) => box.append(el("button", { className: "small", onclick }, text));
  const post = (path, body, done) => (e) => busy(e.target, async () => {
    await api("POST", url + path, body);
    toast(done);
    await refreshDeliveries();
  });
  if (d.status === "배정됨") add("적재 확인", () => openLoad(d));
  if (d.status === "도착" && !d.marker_id) add("짐 내림 확인", post("/unload", { operator: me.name }, "완료했습니다"));
  if (["요청됨", "배정됨", "배송중"].includes(d.status)) add("취소", (e) => confirm("이 배송을 취소할까요?") && post("/cancel", { requested_by: me.name }, "취소했습니다")(e));
  return box.childElementCount ? box : "-";
}

// 날짜 목록: 오늘부터 5일 전까지, 다른 날짜, 전체. day는 고를 날짜이고, 목록에 없으면 넣는다
const DAYS_BACK = 5;
function fillDays(day = $("#filter").session_id.value) {
  const start = Date.parse(today()), label = new Intl.DateTimeFormat("ko-KR", { month: "long", day: "numeric", weekday: "short", timeZone: "UTC" });
  const days = Array.from({ length: DAYS_BACK + 1 }, (_, n) => new Date(start - n * 86400000).toISOString().slice(0, 10));
  if (day && day !== "other" && !days.includes(day)) days.push(day);
  const names = ["오늘 · ", "어제 · "], select = $("#filter").session_id;
  fillSelect(select, [...days.map((d, n) => ({ value: d, text: (names[n] ?? "") + label.format(new Date(d)) })),
    { value: "other", text: "다른 날짜 고르기" }, { value: "", text: "전체 날짜" }]);
  select.value = day;
  $("#other-day").hidden = day !== "other";
}

// 고른 날짜와 모드의 배송 기록을 표로 그린다
async function refreshDeliveries() {
  const f = $("#filter"), query = new URLSearchParams({ limit: 200 });
  const day = f.session_id.value === "other" ? f.other_day.value : f.session_id.value;
  if (f.session_id.value === "other" && !day) return;  // 아직 날짜를 고르지 않았다
  if (day) query.set("session_id", day);
  if (f.elements.mode.value) query.set("mode", f.elements.mode.value);
  const asked = (refreshDeliveries.asked = String(query));
  const list = await api("GET", `/deliveries?${query}`);
  if (asked !== refreshDeliveries.asked) return;  // 그 사이 날짜나 모드를 바꿨으면 예전 답은 버린다
  const key = JSON.stringify([list, materials.map((m) => m.name), zones.map((z) => z.name), robots.map((r) => r.name), workers]);
  if (key === lastRows) return;
  lastRows = key;
  $("#deliveries").replaceChildren(...(list.length ? list.map((d) => row(
    time(d.requested_at), d.mode, nameOf(materials, d.material_id), String(d.quantity), zones.find((z) => z.id === d.dest_zone)?.name ?? "삭제된 구역",
    workers.find((w) => w.marker_id === d.marker_id)?.name ?? "-",
    [d.robot_id, d.robot_id_2].filter(Boolean).map((id) => nameOf(robots, id)).join(", ") || "-",
    badge(d.status), time(d.arrived_at), d.fail_reason ?? "-", actions(d)))
    : [el("tr", {}, el("td", { colSpan: 11, className: "empty" }, "이 조건의 배송 기록이 없습니다"))]));
}

// 적재 확인 창을 연다
function openLoad(d) {
  loading = d;
  const form = $("#load-form");
  $("#load-what").textContent = `${nameOf(materials, d.material_id)} ${d.quantity}개 → ${nameOf(zones, d.dest_zone)}`;
  $("#load-error").textContent = "";
  form.quantity.value = form.quantity.max = d.quantity;
  form.allow_short.checked = false;
  $("#load-dialog").showModal();
}

// ---------- 구역 지정 ----------
// 맵에서 드래그하면 누른 곳과 뗀 곳을 마주 보는 꼭짓점으로 하는 직사각형이 된다
const draft = { editing: null, points: [], cursor: null };
const MIN_SIDE = 0.3;  // m. 서버와 같은 값

// 누른 점과 뗀 점(아직 끄는 중이면 마우스 위치)을 서버로 보낼 구역 값으로 바꾼다
function draftArea() {
  const [a, b] = [draft.points[0], draft.points[1] ?? draft.cursor];
  if (!a || !b) return null;
  const [x1, y1] = worldPoint(...a), [x2, y2] = worldPoint(...b);
  return { x1, y1, x2, y2, area_yaw: map.angle };
}
// 구역의 가로와 세로 길이 (m)
function sizeOf(z) {
  const [a, b, c] = zoneCorners(z), m = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1]) / map.scale;
  return [m(a, b), m(b, c)];
}
const sizeText = (z) => sizeOf(z).map((v) => v.toFixed(1)).join(" × ") + "m";

// 그리는 중인 구역과 안내 글을 그린다
function showDraft() {
  const area = draftArea(), form = $("#zone-form"), count = draft.points.length;
  $("#map-draft").replaceChildren(
    ...(area ? [svg("polygon", { points: zoneCorners(area).map((c) => c.join(",")).join(" ") })] : []),
    ...draft.points.map(([cx, cy]) => svg("circle", { cx, cy, r: 7 })));
  const small = count === 2 && Math.min(...sizeOf(area)) < MIN_SIDE;
  const who = draft.editing ? `${draft.editing.name}: ` : "";
  $("#zone-step").textContent = who + (!map.id ? "맵이 없습니다. 맵을 먼저 올리세요"
    : count === 0 ? "맵에서 구역을 드래그해서 그리세요"
    : count === 1 ? "원하는 크기에서 손을 떼세요" + (area ? ` (${sizeText(area)})` : "")
    : small ? `너무 작습니다. 가로와 세로가 ${MIN_SIDE}m 이상이어야 합니다`
    : `${sizeText(area)}. 이름을 적고 저장하세요`);
  form.querySelector(".primary").disabled = count < 2 || small;
}
// 그리던 구역을 지운다. zone을 주면 그 구역을 다시 지정한다
function resetDraft(zone = null) {
  Object.assign(draft, { editing: zone, points: [], cursor: null });
  $("#zone-form").elements.name.value = zone?.name ?? "";
  showDraft();
}
// 맵과 목록에 저장된 구역을 그린다
function showZones() {
  drawZones(zones.filter((z) => z.id !== draft.editing?.id || draft.points.length === 0));
  $("#zones").replaceChildren(...(zones.length ? zones.map((z) => row(
    el("td", {}, el("strong", {}, z.name), el("div", { className: "hint" }, hasArea(z) ? sizeText(z) : "영역 없음")),
    el("div", { className: "row" },
      el("button", { className: "small", onclick: () => { resetDraft(z); showZones(); } }, hasArea(z) ? "다시 지정" : "맵에서 지정"),
      el("button", { className: "small", onclick: (e) => confirm(`${z.name}을(를) 삭제할까요? 되돌릴 수 없습니다.`) && busy(e.target, async () => {
        await api("DELETE", `/zones/${z.id}`);
        if (draft.editing?.id === z.id) resetDraft();
        toast(`${z.name}을(를) 삭제했습니다`);
        await refreshLists();
      }) }, "삭제"))))
    : [el("tr", {}, el("td", { colSpan: 2, className: "empty" }, "아직 지정한 구역이 없습니다"))]));
}
// 누른 곳을 맵 그림 위의 위치로 바꾼다
function mapPosition(e) {  // 마우스 위치를 그림 위치로. 맵 밖을 누르면 가장 가까운 가장자리로 맞춘다
  const p = new DOMPoint(e.clientX, e.clientY).matrixTransform($("#map").getScreenCTM().inverse());
  return [Math.min(map.width, Math.max(0, p.x)), Math.min(map.height, Math.max(0, p.y))];
}
$("#map").classList.add("drawing");
// 누른 곳이 첫 모서리, 뗀 곳이 반대쪽 모서리. 맵 밖으로 나가도 끊기지 않게 마우스를 붙잡아 둔다
$("#map").onpointerdown = (e) => {
  if (!map.id || e.button !== 0) return;
  e.currentTarget.setPointerCapture(e.pointerId);
  draft.points = [mapPosition(e)];
  draft.cursor = null;
  showDraft();
  showZones();
};
$("#map").onpointermove = (e) => {
  if (draft.points.length !== 1) return;
  draft.cursor = mapPosition(e);
  showDraft();
};
$("#map").onpointerup = (e) => {
  if (draft.points.length !== 1) return;
  const [a, b] = [draft.points[0], mapPosition(e)];
  draft.cursor = null;
  draft.points = Math.hypot(a[0] - b[0], a[1] - b[1]) < 5 ? [] : [a, b];  // 끌지 않고 누르기만 한 것은 무시한다
  showDraft();
  showZones();
  if (draft.points.length === 2) $("#zone-form").elements.name.focus();
};
$("#map").onpointercancel = () => { draft.points = []; draft.cursor = null; showDraft(); showZones(); };
$("#zone-clear").onclick = () => { resetDraft(); showZones(); };
$("#zone-form").onsubmit = (e) => {
  e.preventDefault();
  const body = { name: e.target.elements.name.value, ...draftArea() }, editing = draft.editing;
  busy(e.target.querySelector(".primary"), async () => {
    const zone = await api(editing ? "PATCH" : "POST", editing ? `/zones/${editing.id}` : "/zones", body);
    resetDraft();
    toast(`${zone.name}을(를) 저장했습니다`);
    await refreshLists();
  }).then(showDraft);
};

// ---------- 성능 분석 ----------
// ArUco 인식률과 평균 이동 시간
async function refreshStats() {
  const s = await api("GET", "/analytics");
  $("#aruco-rate").textContent = s.aruco_rate === null ? "기록 없음" : `${s.aruco_rate}%`;
  $("#aruco-count").textContent = s.aruco_total ? `${s.aruco_total}번 중 ${s.aruco_success}번 성공` : "";
  const sec = s.avg_trip_sec === null ? null : Math.round(s.avg_trip_sec);
  $("#trip-avg").textContent = sec === null ? "기록 없음" : sec < 60 ? `${sec}초` : `${Math.floor(sec / 60)}분 ${sec % 60}초`;
  $("#trip-count").textContent = s.trip_count ? `배송 ${s.trip_count}건 기준` : "";
}

// ---------- 시작 ----------
for (const b of document.querySelectorAll("[data-mode]")) b.onclick = () => {
  if (!confirm(`${b.dataset.mode} 모드로 바꿀까요?`)) return;
  busy(b, async () => {
    const m = await api("POST", "/mode", { mode: b.dataset.mode, changed_by: me.name });
    fillDays(m.session_id);
    toast(`${m.mode} 모드로 바꿨습니다`);
    await refreshDeliveries();
  });
};
$("#stop").onclick = (e) => stopRobots(e.target, me.name);
$("#release").onclick = (e) => releaseRobots(e.target, me.name);
$("#refill-form").material_id.onchange = updateRefill;
$("#refill-form").onsubmit = (e) => {
  e.preventDefault();
  const form = e.target;
  form.dataset.sending = "1";
  busy(form.querySelector("button"), async () => {
    await api("POST", "/deliveries", { material_id: form.material_id.value, dest_zone: form.dest_zone.value, quantity: Number(form.quantity.value) });
    toast("보충을 신청했습니다");
    await refreshDeliveries();
  }).then(() => { form.dataset.sending = ""; updateRefill(); });
};
$("#filter").onsubmit = (e) => e.preventDefault();
$("#filter").onchange = () => {
  fillDays();
  refreshDeliveries().catch((e) => toast(e.message, true));
};
$("#load-close").onclick = () => $("#load-dialog").close();
$("#load-form").onsubmit = async (e) => {
  e.preventDefault();
  const form = e.target, button = form.querySelector(".primary");
  button.disabled = true;
  try {
    await api("POST", `/deliveries/${loading.id}/load`, { operator: form.operator.value, quantity: Number(form.quantity.value), allow_short: form.allow_short.checked });
    $("#load-dialog").close();
    toast("적재를 확인했습니다");
    await refreshDeliveries();
  } catch (err) {
    $("#load-error").textContent = err.message;
  } finally {
    button.disabled = false;
  }
};

// 맵, 구역, 인부를 다시 읽는다
async function refreshLists() {
  await loadMap();
  [zones, workers] = await Promise.all([api("GET", "/zones"), api("GET", "/workers")]);
  fillSelect($("#refill-form").dest_zone, zoneOptions(zones));
  showZones();
  showDraft();
}
const every = (ms, work) => { const go = () => work().catch((e) => toast(e.message, true)); go(); setInterval(go, ms); };
$("#stop-note").textContent = CONFIG.robotConnected ? "" : NOT_CONNECTED;
// 관리자인지 확인한 뒤 화면을 채우기 시작한다
async function start() {
  me = await signedIn();
  if (me.role !== "관리자") return location.replace("/");  // 작업자는 들어올 수 없다
  document.body.classList.add("ready");
  $("#who").textContent = `${me.name} (ID ${me.worker_id})`;
  $("#logout").onclick = logout;
  await loadMap().catch((e) => toast(e.message, true));  // 맵이 있어야 로봇을 제자리에 그린다
  fillDays("");
  every(60000, async () => fillDays());  // 자정이 지나면 목록의 오늘도 바뀐다
  every(10000, refreshLists);
  every(3000, async () => { if (mode) await refreshDeliveries(); });
  every(10000, refreshStats);
  live("admin", onLive, (m) => toast(m, true));
}
start();
