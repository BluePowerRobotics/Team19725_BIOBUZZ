/*
 * Auto Studio bridge for the embedded RR Visualizer.
 *
 * The visualizer is a compiled Svelte bundle. Its root component exposes a tiny
 * read/write API through window.__autoStudioRRV when it boots (see the
 * index-*.js patch): { app, parse, serialize }. This bridge translates those
 * internals into the same-origin postMessage protocol that Auto Studio uses.
 *
 * parent -> iframe (window.parent.postMessage):
 *   { source: "auto-studio", type: "ping" }
 *   { source: "auto-studio", type: "load-path", path: <pp.json object|string> }
 *   { source: "auto-studio", type: "request-export" }
 *
 * iframe -> parent:
 *   { source: "rr-visualizer", type: "ready" }
 *   { source: "rr-visualizer", type: "loaded", ok: boolean, error?: string }
 *   { source: "rr-visualizer", type: "path-exported", path: <pp.json object> }
 *
 * "path-exported" fires when Auto Studio asks for the current path, when the
 * user clicks the in-frame "导入到 Auto Studio" button, or when the user uses
 * the visualizer's own Export project as Road Runner JSON action.
 */
(function () {
  "use strict";

  var SOURCE = "rr-visualizer";
  var PARENT_SOURCE = "auto-studio";
  var lastExportText = "";
  var lastExportAt = 0;

  function isEmbedded() {
    try {
      return window.parent && window.parent !== window;
    } catch (e) {
      return false;
    }
  }

  function post(message) {
    message.source = SOURCE;
    try {
      if (window.parent && window.parent !== window) {
        window.parent.postMessage(message, "*");
      }
    } catch (e) {
      /* ignore */
    }
  }

  function rrv() {
    var r = window.__autoStudioRRV;
    if (!r || !r.app || !r.app.files || typeof r.parse !== "function" || typeof r.serialize !== "function") {
      return null;
    }
    return r;
  }

  function currentDoc(api) {
    try {
      return api.app.files.current();
    } catch (e) {
      return null;
    }
  }

  function exportPath() {
    var api = rrv();
    if (!api) {
      post({ type: "path-exported", path: null, error: "visualizer not ready" });
      return null;
    }
    try {
      var doc = currentDoc(api);
      if (!doc) {
        post({ type: "path-exported", path: null, error: "no project open" });
        return null;
      }
      var text = api.serialize(doc, { pretty: true });
      var path = JSON.parse(text);
      markExported(text);
      post({ type: "path-exported", path: path });
      return path;
    } catch (e) {
      post({ type: "path-exported", path: null, error: String((e && e.message) || e) });
      return null;
    }
  }

  function markExported(text) {
    lastExportText = String(text || "").replace(/\s+/g, "");
    lastExportAt = Date.now();
  }

  function loadPath(input) {
    var api = rrv();
    if (!api) {
      post({ type: "loaded", ok: false, error: "visualizer not ready" });
      return;
    }
    try {
      var text = typeof input === "string" ? input : JSON.stringify(input);
      var current = currentDoc(api) || {};
      var parsed = api.parse(text, current.robot);
      if (!parsed || !parsed.ok) {
        post({ type: "loaded", ok: false, error: (parsed && parsed.error) || "无效的路径 JSON" });
        return;
      }
      api.app.files.open(parsed.doc, { saved: true });
      post({ type: "loaded", ok: true });
    } catch (e) {
      post({ type: "loaded", ok: false, error: String((e && e.message) || e) });
    }
  }

  /*
   * Capture the visualizer's own Export project as Road Runner JSON action:
   * the app builds a Blob and calls URL.createObjectURL on it. Read the blob
   * text alongside the original call so the user still gets their download.
   */
  function hookObjectUrl() {
    try {
      var original = URL.createObjectURL;
      if (!original || original.__autoStudioHooked) return;
      var hooked = function (blob) {
        try {
          if (blob && typeof Blob !== "undefined" && blob instanceof Blob) {
            var isJson = (blob.type || "").indexOf("json") >= 0;
            if (isJson) {
              blob.text().then(function (text) {
                var normalized = String(text || "").replace(/\s+/g, "");
                if (Date.now() - lastExportAt < 1500 && normalized === lastExportText) return;
                try {
                  var path = JSON.parse(text);
                  if (path && path.startPoint && Array.isArray(path.lines)) {
                    markExported(text);
                    post({ type: "path-exported", path: path });
                  }
                } catch (e) {
                  /* not a path document */
                }
              });
            }
          }
        } catch (e) {
          /* ignore */
        }
        return original.apply(this, arguments);
      };
      hooked.__autoStudioHooked = true;
      URL.createObjectURL = hooked;
    } catch (e) {
      /* ignore */
    }
  }

  function addImportButton() {
    if (!isEmbedded()) return;
    if (document.getElementById("auto-studio-import-btn")) return;
    var btn = document.createElement("button");
    btn.id = "auto-studio-import-btn";
    btn.type = "button";
    btn.textContent = "导入到 Auto Studio";
    btn.title = "把当前正在编辑的路径传回 Auto Studio";
    btn.style.cssText = [
      "position:fixed",
      "right:12px",
      "bottom:12px",
      "z-index:2147483000",
      "padding:8px 14px",
      "border-radius:10px",
      "border:1px solid #3f3f46",
      "background:#18181b",
      "color:#e4e4e7",
      "font:600 12px/1.2 system-ui,-apple-system,'Segoe UI',sans-serif",
      "box-shadow:0 4px 16px rgba(0,0,0,.45)",
      "cursor:pointer"
    ].join(";");
    btn.addEventListener("mouseenter", function () {
      btn.style.background = "#27272a";
      btn.style.borderColor = "#71717a";
    });
    btn.addEventListener("mouseleave", function () {
      btn.style.background = "#18181b";
      btn.style.borderColor = "#3f3f46";
    });
    btn.addEventListener("click", function (ev) {
      ev.preventDefault();
      ev.stopPropagation();
      exportPath();
    });
    (document.body || document.documentElement).appendChild(btn);
  }

  function announce() {
    post({ type: "ready" });
    addImportButton();
  }

  window.addEventListener("message", function (ev) {
    var data = ev && ev.data;
    if (!data || typeof data !== "object") return;
    if (data.source !== PARENT_SOURCE && data.source !== undefined) return;
    var type = data.type;
    if (type === "ping") {
      if (rrv()) announce();
    } else if (type === "load-path") {
      loadPath(data.path);
    } else if (type === "request-export") {
      exportPath();
    }
  });

  hookObjectUrl();

  // Wait for the compiled visualizer to boot and expose its API.
  function waitForReady() {
    if (rrv()) {
      announce();
      return;
    }
    var tries = 0;
    var timer = setInterval(function () {
      tries += 1;
      if (rrv()) {
        clearInterval(timer);
        announce();
      } else if (tries > 600) {
        clearInterval(timer);
      }
    }, 50);
    document.addEventListener("DOMContentLoaded", addImportButton, { once: true });
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", waitForReady, { once: true });
  } else {
    waitForReady();
  }
})();
