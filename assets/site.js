// Publications: filter by type, search, sort. Code highlighting on post pages.
(function () {
  if (window.hljs) hljs.highlightAll();

  var list = document.getElementById("pubs");
  if (!list) return;
  var items = Array.prototype.slice.call(list.children);
  var q = document.getElementById("q"), sort = document.getElementById("sort");
  var count = document.getElementById("count"), filters = document.getElementById("pubfilters");
  var kind = "all";

  function render() {
    var s = q.value.trim().toLowerCase(), byCites = sort.value === "cites";
    items.sort(function (a, b) {
      var c = b.dataset.c - a.dataset.c, y = b.dataset.y - a.dataset.y;
      return byCites ? (c || y) : (y || c);
    });
    var shown = 0;
    items.forEach(function (li) {
      var ok = (kind === "all" || li.dataset.k.split(" ").indexOf(kind) !== -1) && (!s || li.dataset.s.indexOf(s) !== -1);
      li.hidden = !ok;
      if (ok) shown++;
      list.appendChild(li);
    });
    count.textContent = (count.dataset.tpl || "{n} of {m} items")
      .replace("{n}", shown).replace("{m}", items.length);
  }

  filters.addEventListener("click", function (ev) {
    var b = ev.target.closest("button");
    if (!b) return;
    kind = b.dataset.k;
    filters.querySelectorAll("button").forEach(function (x) { x.setAttribute("aria-pressed", x === b); });
    render();
  });
  q.addEventListener("input", render);
  sort.addEventListener("change", render);
  render();
})();

// Gallery album tabs: show one album at a time.
(function () {
  var tabs = document.getElementById("albums");
  if (!tabs) return;
  tabs.addEventListener("click", function (ev) {
    var b = ev.target.closest("button");
    if (!b) return;
    tabs.querySelectorAll("button").forEach(function (x) { x.setAttribute("aria-selected", x === b); });
    document.querySelectorAll(".gallery[data-album]").forEach(function (g) {
      g.hidden = g.dataset.album !== b.dataset.album;
    });
  });
})();

// Gallery lightbox: click a photo to enlarge; ← → to browse within its album, Esc to close.
(function () {
  if (!document.querySelector("a[data-lightbox]")) return;
  var links = [], box, img, cap, i = 0;

  function show(n) {
    i = (n + links.length) % links.length;
    img.src = links[i].href;
    img.alt = cap.textContent = links[i].dataset.caption || "";
  }
  function close() {
    box.remove(); box = null;
    document.removeEventListener("keydown", key);
  }
  function key(ev) {
    if (ev.key === "Escape") close();
    else if (ev.key === "ArrowRight") show(i + 1);
    else if (ev.key === "ArrowLeft") show(i - 1);
  }
  function open(n) {
    box = document.createElement("div");
    box.className = "lb";
    box.innerHTML = '<img alt=""><p></p><button class="x" aria-label="Close">×</button>' +
      '<button class="pv" aria-label="Previous">‹</button><button class="nx" aria-label="Next">›</button>';
    img = box.querySelector("img"); cap = box.querySelector("p");
    box.addEventListener("click", function (ev) {
      if (ev.target.classList.contains("pv")) show(i - 1);
      else if (ev.target.classList.contains("nx")) show(i + 1);
      else if (ev.target !== img) close();
    });
    document.body.appendChild(box);
    document.addEventListener("keydown", key);
    show(n);
  }
  document.addEventListener("click", function (ev) {
    var a = ev.target.closest("a[data-lightbox]");
    if (!a || box) return;
    ev.preventDefault();
    links = Array.prototype.slice.call(a.closest(".gallery").querySelectorAll("a[data-lightbox]"));
    open(links.indexOf(a));
  });
})();
