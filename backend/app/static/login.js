$("#login-form").addEventListener("submit", async (e) => {
  e.preventDefault();
  const form = e.target, button = form.querySelector("button");
  $("#login-error").textContent = "";
  button.disabled = true;
  try {
    const worker = await api("POST", "/login", { name: form.elements.name.value, worker_id: Number(form.worker_id.value) });
    localStorage.setItem("worker", JSON.stringify({ name: worker.name, worker_id: worker.worker_id }));
    location.href = worker.role === "관리자" ? "/admin" : "/worker";
  } catch (err) {
    $("#login-error").textContent = err.message;
    button.disabled = false;
  }
});
