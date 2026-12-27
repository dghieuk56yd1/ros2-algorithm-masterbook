// Remembers finished lessons in this browser. Nothing is sent anywhere.
(() => {
  const KEY = "masterbook-done";
  let done = new Set();
  try { done = new Set(JSON.parse(localStorage.getItem(KEY) || "[]")); } catch (e) { /* private mode: ticks last until the page closes */ }
  const save = () => { try { localStorage.setItem(KEY, JSON.stringify([...done])); } catch (e) { /* as above */ } };

  for (const box of document.querySelectorAll("input[data-done]")) {
    box.checked = done.has(box.dataset.done);
    box.addEventListener("change", () => { box.checked ? done.add(box.dataset.done) : done.delete(box.dataset.done); save(); });
  }
  for (const row of document.querySelectorAll("tr[data-row]")) row.classList.toggle("done", done.has(row.dataset.row));

  const home = document.getElementById("progress");
  if (!home) return;
  const all = JSON.parse(home.querySelector("script").textContent);
  const first = all.filter(x => x[3]), rest = all.filter(x => !x[3]);
  const count = list => list.filter(x => done.has(x[0])).length;
  const next = first.find(x => !done.has(x[0])) || rest.find(x => !done.has(x[0]));
  const a = document.createElement("a");
  if (next) { a.href = home.dataset.root + "bai/" + next[0] + "/"; a.textContent = next[1] + ". " + next[2]; }
  const line = home.querySelector("p");
  line.textContent = done.size ? (next ? "Học tiếp: " : `Bạn đã học hết ${all.length} bài.`) : "Bắt đầu: ";
  if (next) line.append(a);
  if (!done.size) return;
  const bar = document.createElement("div"), info = document.createElement("p");
  bar.className = "bar";
  bar.innerHTML = `<i style="width:${100 * count(first) / first.length}%"></i>`;
  info.textContent = `Lượt 1: ${count(first)}/${first.length} bài. Lượt 2: ${count(rest)}/${rest.length} bài.`;
  home.append(bar, info);
})();
