"use strict";
/* ---- Start ------------------------------------------------------------ */

new ResizeObserver(resize).observe($("maps"));
// Hiding the events list changes the timeline width but not the maps.
new ResizeObserver(() => {
  drawMarkers();
  faultKey = undefined;
  requestRender();
}).observe($("markers"));
window.addEventListener("resize", resize);
systemDark.addEventListener("change", applyTheme);
applyTheme();
applyPanels();
openFromLink().then(() => {
  if (window.awTest) window.awTest.loadingDone(testReport);
});
