// Team 20357 additions to the Panels page: our logo in the top bar, tab title and icon,
// and our colors as the starting theme. Runs before Panels' own code (see theme.css for colors).
(function () {
  var LOGO = "/biobuzz/logo.svg"; // swap the file for our real logo (any size; shown 2rem tall)
  var TEAM = "20357";

  // Starting theme for Panels' Themes widget. Bump THEME_VERSION after changing it so
  // laptops that already opened Panels pick up the new colors.
  var THEME_VERSION = "2";
  var THEME = {
    baseColor: "#0d0c09",
    textColor: "#f6f1e3",
    brightnessOffset: 10,
    padding: 1,
    tintColor: "#1c1a12",
  };
  try {
    if (localStorage.getItem("biobuzzTheme") !== THEME_VERSION) {
      localStorage.setItem("theme", JSON.stringify(THEME));
      localStorage.setItem("biobuzzTheme", THEME_VERSION);
    }
  } catch (e) {}

  document.title = TEAM + " Panels";
  var icon = document.querySelector("link[rel~='icon']");
  if (icon) icon.href = LOGO;

  function addLogo() {
    var nav = document.querySelector("nav");
    if (!nav || nav.querySelector(".bb-logo")) return;
    var a = document.createElement("a");
    a.className = "bb-logo";
    nav.classList.add("bb-topbar");
    a.href = "/";
    a.title = "Team " + TEAM;
    var img = document.createElement("img");
    img.src = LOGO;
    img.alt = TEAM;
    a.appendChild(img);
    a.appendChild(document.createTextNode(TEAM));
    nav.insertBefore(a, nav.firstChild);
  }

  // Panels builds the page itself and rebuilds the top bar on some page changes.
  new MutationObserver(function () {
    addLogo();
    if (document.title !== TEAM + " Panels") document.title = TEAM + " Panels";
  }).observe(document.documentElement, { childList: true, subtree: true });
})();
