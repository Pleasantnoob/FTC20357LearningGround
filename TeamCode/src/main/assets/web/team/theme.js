// Kill-A-Watt (20357) additions to the Panels page: the skull in the top bar, tab title
// and icon. Colors are in theme.css. Runs before Panels' own code.
(function () {
  var SKULL = "/team/logo.svg";        // skull only (team logo sheet)
  var TITLE = "20357 Kill-A-Watt | Panels";

  document.title = TITLE;
  var icon = document.querySelector("link[rel~='icon']");
  if (icon) icon.href = SKULL;

  function img(src, cls, alt) {
    var i = document.createElement("img");
    i.src = src;
    i.className = cls;
    i.alt = alt;
    return i;
  }

  function addLogo() {
    var nav = document.querySelector("nav");
    if (!nav || nav.querySelector(".kaw-logo")) return;
    nav.classList.add("kaw-topbar");
    var a = document.createElement("a");
    a.className = "kaw-logo";
    a.href = "/";
    a.title = "20357 Kill-A-Watt";
    a.appendChild(img(SKULL, "kaw-skull", "20357 Kill-A-Watt"));
    nav.insertBefore(a, nav.firstChild);
  }

  // Panels builds the page itself and rebuilds the top bar on some page changes.
  new MutationObserver(function () {
    addLogo();
    if (document.title !== TITLE) document.title = TITLE;
  }).observe(document.documentElement, { childList: true, subtree: true });
})();
