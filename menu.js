// Start screen: the simulation stays frozen until menu.running is true.
window.menu = { running: false };

(() => {
  document.body.insertAdjacentHTML('beforeend', `
    <style>
      #menu { position: fixed; inset: 0; z-index: 10; display: flex; align-items: center;
              justify-content: center; background: rgba(0,0,0,.55); color: #fff;
              font: 15px sans-serif; text-align: center; }
      #menu[hidden], #help[hidden], #pauseBtn[hidden] { display: none; }
      #card { background: #151b26; padding: 24px; border-radius: 12px; max-width: 420px;
              max-height: 90%; overflow: auto; }
      #card button, #pauseBtn { margin: 6px; padding: 10px 22px; font-size: 15px;
              border: 0; border-radius: 8px; cursor: pointer; }
      #playBtn { background: #3ccf6e; }
      #help { text-align: left; line-height: 1.7; }
      #count { font-size: 80px; font-weight: bold; }
      #pauseBtn { position: fixed; z-index: 9; top: 0; left: 50%; transform: translateX(-50%); }
    </style>
    <button id="pauseBtn" hidden>Pause (P)</button>
    <div id="menu">
      <div id="count"></div>
      <div id="card">
        <h2>3D Flight Simulator</h2>
        <button id="playBtn">Play</button>
        <button id="helpBtn">Instructions</button>
        <div id="help" hidden>
          <b>Controls</b><br>
          &darr; / &uarr; : nose up / down<br>
          &larr; / &rarr; : roll left / right<br>
          A / D : rudder, steering on the ground<br>
          W / S : throttle up / down<br>
          B : brake &nbsp; V : change view<br>
          G : restart on runway &nbsp; R : restart in air<br>
          P or Esc : pause<br><br>
          <b>Take-off from the runway</b><br>
          Hold W to full throttle, keep straight with A / D,
          then gently hold &darr; at about 60 kt.
        </div>
      </div>
    </div>`);

  const el = (id) => document.getElementById(id);
  let timer = null;

  function show(paused) {
    el('menu').hidden = !paused;
    el('pauseBtn').hidden = paused;
  }

  function pause() {
    clearInterval(timer);
    timer = null;
    menu.running = false;
    el('count').textContent = '';
    el('card').hidden = false;
    el('playBtn').textContent = 'Resume';
    show(true);
  }

  function play() {
    document.activeElement.blur();   // so Space or Enter cannot press the button again
    let n = 3;
    el('card').hidden = true;
    el('count').textContent = n;
    timer = setInterval(() => {
      n -= 1;
      el('count').textContent = n;
      if (n > 0) return;
      clearInterval(timer);
      timer = null;
      menu.running = true;
      show(false);
    }, 1000);
  }

  el('playBtn').onclick = play;
  el('helpBtn').onclick = () => { el('help').hidden = !el('help').hidden; };
  el('pauseBtn').onclick = pause;
  addEventListener('keydown', (e) => {
    if ((e.code === 'KeyP' || e.code === 'Escape') && (menu.running || timer)) pause();
  });
})();