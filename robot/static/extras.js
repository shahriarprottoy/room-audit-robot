// Dashboard extras: battery, obstacle and live map. Uses the mqtt.js already on the page.
(function () {
  const css = `
  #xtr{display:grid;gap:12px;margin:12px 0;font-family:inherit}
  #xtr .xc{background:rgba(255,255,255,.06);border:1px solid rgba(255,255,255,.12);border-radius:14px;padding:14px}
  #xtr h3{margin:0 0 8px;font-size:15px;letter-spacing:.5px;text-transform:uppercase;opacity:.75}
  #xtr .row{display:grid;grid-template-columns:1fr 1fr;gap:12px}
  #xtr .big{font-size:26px;font-weight:700}
  #xtr .bar{height:10px;border-radius:6px;background:rgba(255,255,255,.12);overflow:hidden;margin-top:8px}
  #xtr .bar i{display:block;height:100%;width:0;background:#5EE6A0;transition:width .6s,background .6s}
  #xtr .sub{font-size:13px;opacity:.7;margin-top:6px}
  #xtr-banner{display:none;position:fixed;left:12px;right:12px;top:12px;z-index:999;padding:14px 16px;border-radius:12px;
    font-weight:700;color:#1a0d00;background:#FFB547;box-shadow:0 8px 24px rgba(0,0,0,.4)}
  #xtr svg text{font:600 12px system-ui,sans-serif;fill:#cfd6e6}
  @keyframes xpulse{0%{r:9}50%{r:13}100%{r:9}}
  #xtr .pulse{animation:xpulse 1s infinite}`;
  const st = document.createElement("style"); st.textContent = css; document.head.appendChild(st);

  const box = document.createElement("section"); box.id = "xtr";
  box.innerHTML = `
   <div class="row">
    <div class="xc"><h3>Battery</h3><div class="big" id="xb-v">–</div>
      <div class="bar"><i id="xb-bar"></i></div><div class="sub" id="xb-s">waiting…</div></div>
    <div class="xc"><h3>Path ahead</h3><div class="big" id="xo-d">–</div>
      <div class="sub" id="xo-s">waiting…</div></div>
   </div>
   <div class="xc"><h3>Live map</h3>
    <svg id="xm" viewBox="0 0 320 170" width="100%">
      <path id="xm-track" d="M80,25 H240 A60,60 0 0 1 240,145 H80 A60,60 0 0 1 80,25 Z"
        fill="none" stroke="#3DD9F5" stroke-opacity=".35" stroke-width="10" stroke-linecap="round"/>
      <g id="xm-zones"></g>
      <circle id="xm-bot" r="9" fill="#FFB547" stroke="#0C101F" stroke-width="3" cx="80" cy="25"/>
    </svg>
    <div class="sub" id="xm-s">waiting for the robot…</div></div>`;
  const banner = document.createElement("div"); banner.id = "xtr-banner";
  document.body.appendChild(banner);
  const first = document.body.firstElementChild;
  (first && first.nextSibling) ? document.body.insertBefore(box, first.nextSibling) : document.body.appendChild(box);

  const $ = id => document.getElementById(id);
  let audio;
  function beep() {
    try {
      audio = audio || new (window.AudioContext || window.webkitAudioContext)();
      const o = audio.createOscillator(), g = audio.createGain();
      o.frequency.value = 880; g.gain.value = .15; o.connect(g); g.connect(audio.destination);
      o.start(); o.stop(audio.currentTime + .25);
    } catch (e) {}
    if (navigator.vibrate) navigator.vibrate([200, 100, 200]);
  }
  let bannerTimer;
  function alertMsg(text, keep) {
    banner.textContent = text; banner.style.display = "block"; beep();
    clearTimeout(bannerTimer);
    if (!keep) bannerTimer = setTimeout(() => banner.style.display = "none", 6000);
  }
  document.addEventListener("click", () => { try { audio = audio || new AudioContext(); audio.resume(); } catch (e) {} }, { once: true });

  // ---- live map ----
  const track = $("xm-track"), L = track.getTotalLength();
  let zones = [], lastPos = null;
  function at(frac) { const p = track.getPointAtLength(((frac % 1) + 1) % 1 * L); return p; }
  function drawZones(list) {
    zones = list; const g = $("xm-zones"); g.innerHTML = "";
    list.forEach((z, i) => {
      const p = at(i / list.length);
      g.insertAdjacentHTML("beforeend",
        `<rect id="xz-${i}" x="${p.x - 7}" y="${p.y - 7}" width="14" height="14" rx="3" fill="#EEF1F7"/>
         <text x="${p.x}" y="${p.y + (p.y < 85 ? -14 : 26)}" text-anchor="middle">${z}</text>`);
    });
  }
  function showPos(d) {
    if (!zones.length || zones.join() !== (d.zones || []).join()) drawZones(d.zones || []);
    const n = zones.length || 1, atZone = d.state === "scanning" && d.zone;
    const i = Math.max(0, zones.indexOf(atZone ? d.zone : d.from));
    const frac = atZone ? i / n : (i + (d.progress || 0)) / n;
    const p = at(frac), bot = $("xm-bot");
    bot.setAttribute("cx", p.x); bot.setAttribute("cy", p.y);
    bot.setAttribute("fill", d.state === "blocked" ? "#FF7A7A" : d.state === "scanning" ? "#3DD9F5" : "#FFB547");
    bot.classList.toggle("pulse", d.state === "scanning" || d.state === "blocked");
    zones.forEach((z, k) => { const r = $("xz-" + k); if (r) r.setAttribute("fill", z === d.zone ? "#3DD9F5" : "#EEF1F7"); });
    $("xm-s").textContent = {
      scanning: d.zone ? `Scanning ${d.zone}` : "Manual scan", driving: `Driving ${d.from} → ${d.to}`,
      blocked: `Stopped: obstacle between ${d.from} and ${d.to}`, idle: "Stopped"
    }[d.state] || d.state;
  }

  // ---- MQTT ----
  const c = mqtt.connect(`ws://${location.hostname}:9001`, { clientId: "dash-extras-" + Math.random().toString(16).slice(2, 8) });
  c.on("connect", () => c.subscribe(["robot/battery", "robot/obstacle", "robot/position"]));
  let wasBlocked = false, wasLow = false;
  c.on("message", (t, m) => {
    let d; try { d = JSON.parse(m.toString()); } catch (e) { return; }
    if (t === "robot/battery") {
      $("xb-v").textContent = `${d.percent}%`;
      const bar = $("xb-bar"); bar.style.width = d.percent + "%";
      bar.style.background = d.low ? "#FF7A7A" : d.percent < 50 ? "#FFB547" : "#5EE6A0";
      $("xb-s").textContent = `${d.voltage.toFixed(2)} V` + (d.low ? " · LOW, charge soon" : "");
      if (d.low && !wasLow) alertMsg(`Battery low: ${d.voltage.toFixed(2)} V. Charge the robot soon.`);
      wasLow = d.low;
    } else if (t === "robot/obstacle") {
      $("xo-d").textContent = d.distance != null ? `${Math.round(d.distance)} cm` : "–";
      $("xo-d").style.color = d.blocked ? "#FF7A7A" : "";
      $("xo-s").textContent = d.blocked ? "Obstacle! Robot stopped" : "Clear";
      if (d.blocked && !wasBlocked) alertMsg(`Obstacle on the line at ${Math.round(d.distance)} cm. Robot stopped.`, true);
      if (!d.blocked && wasBlocked) { banner.style.display = "none"; }
      wasBlocked = d.blocked;
    } else if (t === "robot/position") {
      lastPos = d; showPos(d);
    }
  });
})();
