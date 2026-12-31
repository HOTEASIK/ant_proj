const STEPS = ["요청됨", "배정됨", "배송중", "도착", "완료"];
const ENDED = ["완료", "실패", "취소"];
const WAITING = { 요청됨: "쉬는 로봇을 기다리는 중", 배정됨: "자재를 싣는 중", 배송중: "가는 중", 도착: "도착했습니다", 완료: "받았습니다", 실패: "배송하지 못했습니다", 취소: "취소했습니다" };
let me, materials = [], zones = [], robots = [], deliveries = null, shown = "";

const nameOf = (list, id) => list.find((x) => x.id === id)?.name;

// 자재, 구역, 모드를 다시 읽어 호출 칸을 채운다
async function refreshLists() {
  let mode;
  [materials, zones, mode] = await Promise.all([api("GET", "/materials"), api("GET", "/zones"),
    api("GET", "/mode").catch((e) => { if (e.status === 404) return null; throw e; })]);
  const form = $("#call-form");
  const choices = zoneOptions(zones);
  fillSelect(form.dest_zone, [{ value: "", text: choices.length ? "구역을 고르세요" : "아직 지정된 구역이 없습니다" }, ...choices]);
  showZones();
  fillSelect(form.material_id, materialOptions(materials));
  updateLimit();
  applyMode(mode);
  $("#session").textContent = mode ? `${mode.session_id} · ${mode.mode} 모드` : "모드 미설정";
  showDeliveries();
}

// 맵에서 구역을 누르면 호출할 구역으로 고른다
function showZones() {
  const select = $("#call-form").dest_zone;
  drawZones(zones, select.value, (z) => {
    select.value = z.id;
    showZones();
    toast(`${z.name}을(를) 골랐습니다`);
  });
}

// 보낼 수 없는 자재면 호출 버튼을 끈다
function updateLimit() {
  const form = $("#call-form");
  form.querySelector("button").disabled = !showLimit(form, materials, $("#call-hint"));
}

// ---------- 내 배송 ----------
// 배송 카드의 제목. 배송중이고 도착 시각을 알면 그 시각
function headline(d) {
  if (d.status === "배송중" && d.eta_at) {
    const min = Math.round((new Date(d.eta_at) - Date.now()) / 60000);
    return ["예상 도착 시간", `${time(d.eta_at)} (${min > 0 ? `약 ${min}분 뒤` : "곧 도착"})`];
  }
  return ["지금 상태", WAITING[d.status]];
}

// 배송 카드의 버튼을 눌렀을 때 서버에 보내는 함수를 만든다
function press(action, body, done) {
  return (e) => busy(e.target, async () => {
    await api("POST", action, body);
    toast(done);
  });
}

// 배송 한 건을 카드로 그린다. 상태에 맞는 버튼만 나온다
function deliveryCard(d) {
  const [label, text] = headline(d);
  const robotNames = [d.robot_id, d.robot_id_2].filter(Boolean).map((id) => nameOf(robots, id)).filter(Boolean).join(", ");
  const what = [`${nameOf(materials, d.material_id) ?? "자재"} ${d.quantity}개`, nameOf(zones, d.dest_zone) ?? "삭제된 구역", robotNames].filter(Boolean).join(" · ");
  const url = `/deliveries/${d.id}`, buttons = el("div", { className: "buttons" });
  if (!ENDED.includes(d.status)) {
    buttons.append(el("button", { className: "primary", disabled: d.status !== "도착", onclick: press(url + "/complete", { marker_id: me.marker_id }, "수령을 확인했습니다") }, "수령 확인"));
    if (d.status === "도착") buttons.append(el("button", { onclick: press(url + "/hold", { marker_id: me.marker_id }, "출발을 미뤘습니다") }, "아직 내리는 중"));
    else buttons.append(el("button", { className: "plain", onclick: (e) => confirm("이 배송을 취소할까요?") && press(url + "/cancel", { requested_by: me.marker_id }, "취소했습니다")(e) }, "배송 취소"));
  }
  const at = STEPS.indexOf(d.status);
  return el("article", { className: "delivery" },
    el("p", { className: "hint" }, label), el("p", { className: "big" }, text), el("p", { className: "what" }, what),
    d.status === "실패" && d.fail_reason ? el("p", { className: "error" }, `이유: ${d.fail_reason}`) : null,
    buttons,
    at >= 0 ? el("ol", { className: "steps" }, ...STEPS.map((s, i) => el("li", { className: i < at ? "past" : i === at ? "now" : "", ...(i === at && { ariaCurrent: "step" }) }, s))) : null);
}

// 진행 중인 배송을 보여 준다
function showDeliveries() {
  if (!deliveries) return;
  const active = deliveries.filter((d) => !ENDED.includes(d.status));
  const list = active.length ? active : deliveries.slice(0, 1);  // 진행 중인 게 없으면 마지막 결과를 보여준다
  // 누르는 도중에 버튼이 바뀌지 않도록 내용이 달라질 때만 다시 그린다
  const key = JSON.stringify([list, list.map(headline), materials.map((m) => m.name), zones.map((z) => z.name), robots.map((r) => r.name)]);
  if (key === shown) return;
  shown = key;
  $("#deliveries").replaceChildren(...(list.length ? list.map(deliveryCard) : [el("p", { className: "empty" }, "아직 요청한 배송이 없습니다. 위에서 터틀봇을 호출하세요.")]));
}

// 정지된 로봇이 있으면 알리고 해제 버튼을 보여 준다. 움직일 수 있는 로봇이 남아 있으면 비상정지 버튼도 남겨 둔다
function showStop() {
  const stopped = robots.filter((r) => r.emergency_stop).map((r) => r.name);
  $("#stop-note").textContent = [stopped.length ? `${stopped.join(", ")} 정지 중` : "", CONFIG.robotConnected ? "" : NOT_CONNECTED].filter(Boolean).join(" · ");
  $("#stop").hidden = robots.length > 0 && stopped.length === robots.length;
  $("#release").hidden = !stopped.length;
}

// 로그인을 확인한 뒤 화면을 채우기 시작한다
async function start() {
  me = await signedIn();
  $("#who").textContent = `${me.name} (ID ${me.worker_id}, 마커 ${me.marker_id})`;
  $("#logout").onclick = logout;
  $("#stop").onclick = (e) => stopRobots(e.target, me.marker_id);
  $("#release").onclick = (e) => releaseRobots(e.target, me.name);
  const form = $("#call-form");
  form.material_id.onchange = updateLimit;
  form.dest_zone.onchange = showZones;
  form.onsubmit = (e) => {
    e.preventDefault();
    busy(form.querySelector("button"), async () => {
      await api("POST", "/deliveries", { material_id: form.material_id.value, dest_zone: form.dest_zone.value, quantity: Number(form.quantity.value), marker_id: me.marker_id });
      form.quantity.value = 1;
      toast("터틀봇을 호출했습니다");
      await refreshLists();
    }).then(updateLimit);
  };
  const lists = () => loadMap().then(refreshLists).catch((e) => toast(e.message, true));
  await lists();
  setInterval(lists, 5000);
  live(`state?marker_id=${encodeURIComponent(me.marker_id)}`, (data) => { deliveries = data.deliveries; showDeliveries(); }, (m) => toast(m, true));
  live("cctv", (data) => { robots = data.robots; drawRobots(robots); showStop(); showDeliveries(); }, () => {});
}
showStop();
$("#stop").disabled = false;
start();
