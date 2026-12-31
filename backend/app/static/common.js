// 모든 화면이 같이 쓰는 함수
const $ = (selector) => document.querySelector(selector);
const CONFIG = {
  robotConnected: document.body.dataset.robotConnected === "true",
  maxPayload: Number(document.body.dataset.maxPayload),
  robotTimeout: Number(document.body.dataset.robotTimeout),
};

// 태그 만들기. 글자는 항상 텍스트로 넣어서 DB 값에 HTML이 섞여도 실행되지 않는다
function el(tag, props = {}, ...children) {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children.filter((c) => c !== null && c !== undefined));
  return node;
}

// ---------- 서버와 통신 ----------
// 서버에 요청하고 답을 돌려준다. 거절되면 이유를 담은 오류를 낸다
async function api(method, path, body) {
  let res;
  try {
    res = await fetch("/api" + path, {
      method,
      headers: body ? { "Content-Type": "application/json" } : {},
      body: body && JSON.stringify(body),
    });
  } catch {
    throw new Error("서버에 연결할 수 없습니다");
  }
  const data = await res.json().catch(() => ({}));
  if (!res.ok) {
    const error = new Error(typeof data.detail === "string" ? data.detail : "입력한 값을 확인하세요");
    error.status = res.status;
    throw error;
  }
  return data;
}

// ---------- 로그인 ----------
// 저장한 로그인 정보를 지우고 처음 화면으로
function logout() {
  localStorage.removeItem("worker");
  location.replace("/");
}

// 로그인한 사람의 정보를 돌려준다. 로그인하지 않았으면 처음 화면으로 보낸다
async function signedIn() {
  const saved = JSON.parse(localStorage.getItem("worker") ?? "null");
  while (saved) {
    try {
      return await api("POST", "/login", saved);  // 그 사이 정보가 바뀌었을 수 있어 다시 확인한다
    } catch (e) {
      if (e.status === 401 || e.status === 422) break;
      toast(e.message, true);
      await new Promise((again) => setTimeout(again, 3000));
    }
  }
  logout();
  return new Promise(() => {});  // 화면이 바뀔 때까지 아무것도 하지 않는다
}

// 끊기면 2초마다 다시 연결한다
function live(path, onData, onLost) {
  const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws/${path}`);
  ws.onmessage = (e) => {
    const data = JSON.parse(e.data);
    data.detail ? onLost(data.detail) : onData(data);
  };
  ws.onclose = () => {
    onLost("서버와 연결이 끊겨 다시 연결하는 중입니다");
    setTimeout(() => live(path, onData, onLost), 2000);
  };
}

// 로봇 카메라. 화면을 안 보는 동안에는 끊어서 로봇의 와이파이를 아낀다
function watchCamera(name, onPicture, onLost) {
  let ws;
  const open = () => {
    if (document.hidden || ws) return;
    const mine = (ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws/camera/${encodeURIComponent(name)}`));
    mine.onmessage = (e) => (typeof e.data === "string" ? onLost(JSON.parse(e.data).detail) : onPicture(e.data));
    mine.onclose = () => {
      if (ws === mine) ws = null;
      onLost("카메라 연결 중");
      setTimeout(open, 2000);
    };
  };
  document.addEventListener("visibilitychange", () => (document.hidden ? ws?.close() : open()));
  open();
}

let toastTimer;
// 화면 아래에 잠깐 뜨는 알림
function toast(message, bad = false) {
  const box = $("#toast");
  box.textContent = message;
  box.className = bad ? "bad" : "";
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => (box.textContent = ""), bad ? 6000 : 3000);
}

// 누르는 동안 버튼을 잠가서 두 번 눌리지 않게 한다
async function busy(button, work) {
  button.disabled = true;
  try {
    return await work();
  } catch (e) {
    toast(e.message, true);
  } finally {
    button.disabled = false;
  }
}

// ---------- 표시 ----------
const clock = new Intl.DateTimeFormat("ko-KR", { hour: "2-digit", minute: "2-digit", hourCycle: "h23", timeZone: "Asia/Seoul" });
const time = (iso) => (iso ? clock.format(new Date(iso)) : "-");

// 몇 초 전, 몇 분 전으로 바꾼다
function ago(iso) {
  const sec = Math.max(0, Math.round((Date.now() - new Date(iso)) / 1000));
  if (sec < 60) return `${sec}초 전`;
  if (sec < 3600) return `${Math.floor(sec / 60)}분 전`;
  if (sec < 86400) return `${Math.floor(sec / 3600)}시간 전`;
  return `${Math.floor(sec / 86400)}일 전`;
}
const isOld = (robot) => Date.now() - new Date(robot.updated_at) > CONFIG.robotTimeout * 1000;

const STATUS_CLASS = { 배송중: "move", 배정됨: "move", 복귀중: "move", 도착: "good", 완료: "good", 실패: "bad", 오류: "bad", 취소: "" };
const badge = (text) => el("span", { className: "badge " + (STATUS_CLASS[text] ?? "") }, text);

// 밤 모드면 어두운 색으로 바꾼다
function applyMode(mode) {
  document.body.classList.toggle("night", mode?.mode === "밤");
}

// 이미 고른 값을 지키면서 목록만 바꾼다
function fillSelect(select, options) {
  const key = JSON.stringify(options);
  if (select.dataset.key === key) return;
  const before = select.value;
  select.dataset.key = key;
  select.replaceChildren(...options.map((o) => el("option", { value: o.value, disabled: !!o.disabled }, o.text)));
  const keep = options.find((o) => o.value === before && !o.disabled) ?? options.find((o) => !o.disabled);
  select.value = keep ? keep.value : "";
}

// ---------- 자재 ----------
// 이 자재를 보낼 수 없는 이유. 보낼 수 있으면 빈 글자
function materialProblem(m) {
  if (!m.robot_count) return "로봇 대수 미정";
  if (!m.property?.mass_kg) return "무게 미입력";
  if (m.available_qty < 1) return "재고 없음";
  if (maxQuantity(m) < 1) return "너무 무거움";
  return "";
}
// 서버가 다시 확인하지만, 누르기 전에 알 수 있게 미리 계산한다
function maxQuantity(m) {
  const byWeight = Math.floor((CONFIG.maxPayload * m.robot_count) / m.property.mass_kg + 1e-9);
  return Math.min(byWeight, m.available_qty, 255);
}
const materialOptions = (materials) => materials.map((m) => {
  const problem = materialProblem(m);
  return { value: m.id, disabled: !!problem, text: `${m.name} (${problem || m.available_qty + "개 남음"})` };
});
const hasArea = (z) => z.x1 !== null;
const zoneOptions = (zones) => zones.filter(hasArea).map((z) => ({ value: z.id, text: z.name }));

// 고른 자재를 한 번에 몇 개까지 보낼 수 있는지 보여 준다. 보낼 수 있으면 true
function showLimit(form, materials, hint) {
  const m = materials.find((x) => x.id === form.material_id.value);
  const max = m && !materialProblem(m) ? maxQuantity(m) : 0;
  form.quantity.max = max || "";
  hint.textContent = max ? `한 번에 ${max}개까지 · 로봇 ${m.robot_count}대가 옮깁니다` : "지금 보낼 수 있는 자재가 없습니다";
  return max > 0;
}

// ---------- 지도 ----------
const SVG = "http://www.w3.org/2000/svg";
// SVG 도형 하나를 만든다
function svg(tag, attrs, ...children) {
  const node = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) node.setAttribute(k, v);
  node.append(...children);
  return node;
}
// 화면의 지도는 똑바로 세워서 그린다. angle은 원래 맵이 기울어진 각도, left와 top은 세운 지도의 왼쪽과 위쪽 끝(m),
// scale은 1m가 그림에서 몇 칸인지. 처음 값은 map.html의 기본 그림
const MAP_WIDTH = 750;
let map = { id: null, width: MAP_WIDTH, height: 233, scale: 100, angle: 0, left: 0, top: 2.33 };

// DB의 가장 최근 맵을 그린다. 맵이 없으면 기본 그림을 그대로 쓴다
async function loadMap() {
  const info = await api("GET", "/maps/latest").catch((e) => { if (e.status === 404) return null; throw e; });
  if (!info || info.id === map.id) return;
  const { angle, rings } = await api("GET", `/maps/${info.id}/shape`);
  if (!rings.length) throw new Error("맵에서 바닥을 찾지 못했습니다. pgm 파일을 확인하세요");
  const xs = rings.flat().map((p) => p[0]), ys = rings.flat().map((p) => p[1]);
  const left = Math.min(...xs), top = Math.max(...ys), scale = MAP_WIDTH / (Math.max(...xs) - left);
  map = { id: info.id, width: MAP_WIDTH, height: (top - Math.min(...ys)) * scale, scale, angle, left, top };
  $("#map-floor").setAttribute("d", rings.map((ring) =>
    "M" + ring.map(([x, y]) => `${((x - left) * scale).toFixed(1)} ${((top - y) * scale).toFixed(1)}`).join("L") + "Z").join(""));
  $("#map").setAttribute("viewBox", `-12 -12 ${MAP_WIDTH + 24} ${map.height + 24}`);
  $("#map-default").style.display = "none";
}

// ROS 맵 좌표(m)를 그림 위치로. 그림은 위가 0이라 y를 뒤집는다
function mapPoint(x, y) {
  const cos = Math.cos(map.angle), sin = Math.sin(map.angle);
  return [(x * cos + y * sin - map.left) * map.scale, (map.top - (y * cos - x * sin)) * map.scale];
}
// 그림 위치를 ROS 맵 좌표(m)로
function worldPoint(px, py) {
  const cos = Math.cos(map.angle), sin = Math.sin(map.angle), u = px / map.scale + map.left, v = map.top - py / map.scale;
  return [u * cos - v * sin, u * sin + v * cos];
}

// 직사각형 구역의 네 꼭짓점을 그림 위치로
function zoneCorners(z) {
  const cos = Math.cos(z.area_yaw), sin = Math.sin(z.area_yaw), dx = z.x2 - z.x1, dy = z.y2 - z.y1;
  const w = dx * cos + dy * sin, h = dy * cos - dx * sin;
  return [[0, 0], [w, 0], [w, h], [0, h]].map(([a, b]) => mapPoint(z.x1 + a * cos - b * sin, z.y1 + a * sin + b * cos));
}

// 맵에서 지정한 구역만 그린다. onPick을 주면 누를 수 있다
let zonesKey = "";
function drawZones(zones, selected, onPick) {
  const key = JSON.stringify([map.id, selected, zones]);
  if (key === zonesKey) return;  // 누르는 도중에 사라지지 않도록 달라질 때만 다시 그린다
  zonesKey = key;
  $("#map-zones").replaceChildren(...zones.filter(hasArea).map((z) => {
    const corners = zoneCorners(z), center = [0, 1].map((i) => (corners[0][i] + corners[2][i]) / 2);
    const g = svg("g", { class: "zone" + (z.id === selected ? " selected" : "") + (onPick ? " pick" : "") },
      svg("polygon", { points: corners.map((c) => c.join(",")).join(" ") }),
      svg("text", { x: center[0], y: center[1] + 8 }, z.name));
    if (onPick) g.onclick = () => onPick(z);
    return g;
  }));
}

// 실시간 위치. 같은 도형을 옮겨서 부드럽게 움직이게 한다. 위치를 받은 적이 없는 로봇은 그리지 않는다
const robotShapes = new Map();
const ROBOT_COLORS = { robot4: "#2f9e44", robot5: "#1c7ed6" };  // 거북이 색. 다른 이름은 초록색

// 위에서 본 거북이. 머리(오른쪽)가 로봇의 앞이다. 배터리와 경고 마크는 거북이가 돌아도 똑바로 서 있다
function turtle(name) {
  const dot = (cx, cy, r) => svg("circle", { cx, cy, r });
  const body = svg("g", { class: "turtle" }, dot(20, 0, 6.5), dot(10.5, -13.5, 5), dot(10.5, 13.5, 5), dot(-10.5, -13.5, 5), dot(-10.5, 13.5, 5),
    svg("circle", { r: 15, class: "shell" }));
  const battery = svg("g", { class: "battery" }, svg("rect", { x: -9, y: -5.5, width: 16, height: 11, rx: 2 }),
    svg("path", { d: "M9 -2V2" }), svg("path", { class: "bolt", d: "M0.5 -4L-4 0.8H-1.2L-2.5 4L2 -0.8H-0.8Z" }));
  const warning = svg("g", { class: "warning" }, svg("path", { d: "M0 -10L11 9H-11Z" }), svg("path", { class: "mark", d: "M0 -3V2.5M0 6V6.1" }));
  const g = svg("g", {}, body, battery, warning, svg("text", {}));
  g.style.setProperty("--turtle", ROBOT_COLORS[name] ?? "#2f9e44");
  return g;
}

// 맵에 보여 줄 로봇의 상태. 도킹해서 멈춰 있는 것은 비상정지로 보지 않는다
function robotState(r) {
  if (r.moving) return "moving";
  if (r.docked) return "docked";
  return r.emergency_stop ? "stopped" : "";
}
const STATE_TEXT = { moving: " 운행", docked: " 도킹", stopped: " 비상정지" };

function drawRobots(robots) {
  const seen = robots.filter((r) => r.pos_x !== null);
  for (const [name, g] of robotShapes) if (!seen.some((r) => r.name === name)) { g.remove(); robotShapes.delete(name); }
  const labels = [];  // 이미 쓴 이름표 자리
  for (const r of seen) {
    let g = robotShapes.get(r.name);
    if (!g) {
      g = turtle(r.name);
      robotShapes.set(r.name, g);
      $("#map-robots").append(g);
    }
    const [px, py] = mapPoint(r.pos_x, r.pos_y), body = g.firstChild, label = g.lastChild, state = robotState(r);
    const x = Math.min(map.width - 10, Math.max(10, px)), y = Math.min(map.height - 10, Math.max(10, py));
    g.setAttribute("class", `robot ${state}${r.connected ? "" : " old"}`);
    g.style.transform = `translate(${x}px, ${y}px)`;
    body.setAttribute("transform", `rotate(${((map.angle - r.pos_yaw) * 180) / Math.PI})`);
    // 움직임은 로봇이 보내는 실제 속도로 정한다. 속도가 안 들어오면 이름만 쓴다
    label.textContent = r.name + (STATE_TEXT[state] ?? (r.moving === null ? "" : " 정지")) + (r.connected ? "" : " · 마지막 위치");
    const half = label.getComputedTextLength() / 2, size = parseFloat(getComputedStyle(label).fontSize);
    const cx = Math.min(map.width - half, Math.max(half, x));
    const hit = (cy) => labels.some((l) => Math.abs(l.cx - cx) < l.half + half && Math.abs(l.cy - cy) < size + 1);
    const below = y <= map.height - size - 32 && !hit(y + size + 25), cy = y + (below ? size + 25 : -32);
    labels.push({ cx, cy, half });
    label.setAttribute("x", cx - x);
    label.setAttribute("y", cy - y);
  }
  const missing = robots.filter((r) => r.pos_x === null).map((r) => r.name);
  $("#map-note").textContent = missing.length ? `${missing.join(", ")}: 위치 수신 전` : "";
}

// ---------- 비상정지 ----------
// 급한 버튼이라 다시 묻지 않고 바로 보낸다
async function stopRobots(button, requestedBy, name) {
  await busy(button, async () => {
    let result;
    try {
      result = await api("POST", "/robots/stop", { requested_by: requestedBy, ...(name && { name }) });
    } catch (e) {
      throw new Error(`정지 명령을 보내지 못했습니다. 로봇의 실제 정지 버튼을 누르세요. (${e.message})`);
    }
    if (result.failed.length) throw new Error(`${result.failed.join(", ")}: 응답이 없습니다. 로봇의 실제 정지 버튼을 누르세요`);
    if (!result.robot_connected) toast("정지로 기록했지만, 아직 로봇과 연결되지 않아 실제 로봇은 멈추지 않습니다", true);
    else toast(`${result.done.join(", ")} 정지했습니다`);
  });
}
// 비상정지 해제. 로봇이 바로 움직일 수 있어 한 번 확인한다. name이 없으면 모든 로봇
function releaseRobots(button, approvedBy, name) {
  if (!confirm(`${name ?? "모든 로봇"}의 비상정지를 해제할까요?\n로봇이 바로 움직일 수 있으니 주변을 먼저 확인하세요.`)) return;
  return busy(button, async () => {
    const r = await api("POST", "/robots/release", { approved_by: approvedBy, ...(name && { name }) });
    if (r.failed.length) throw new Error(`${r.failed.join(", ")}: 해제하지 못했습니다`);
    toast(`${r.done.join(", ")} 정지를 해제했습니다`);
  });
}
const NOT_CONNECTED = "연결 전: 실제 로봇은 안 멈춤";
