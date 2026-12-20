export function initRecordings(config) {
    const byId = id => document.getElementById(id);
    const menu = byId('featureSelect');
    const mode = byId('tbt');
    const master = byId('masterMode');
    const record = byId('recordVideo');
    const status = byId('recordStatus');
    const step = byId('frameStep');
    const slider = byId('seekVideo');
    const play = byId('playVideo');
    const live = byId('goLive');
    const clear = byId('clearVideo');
    let channel, state, timer, dragging = false;
    let pendingRecord = false;
    let review = false;
    if (location.hash === '#video') menu.value = 'video';

    function clock(seconds) {
        return [seconds / 3600, seconds / 60 % 60, seconds % 60]
            .map(n => String(Math.floor(n)).padStart(2, '0')).join(':');
    }

    function send(action, fields = {}) {
        if (channel?.readyState === 'open') channel.send(JSON.stringify({ action, ...fields }));
    }

    function render() {
        const duration = state?.duration || 0;
        const replay = state?.position != null;
        const direct = mode.value === 'Direct_Control';
        record.disabled = !state && !(direct && config.robotName);
        record.checked = !!state?.enabled;
        status.dataset.active = String(record.checked);
        status.textContent = state?.error || (!state
            ? direct ? 'Use server mode to manage recordings' : 'Connect through server to record'
            : state.enabled ? 'Recording · Stops on disconnect'
            : duration ? 'Recording off' : 'No recordings');
        if (state && document.activeElement !== step) step.value = state.every;
        step.disabled = !state;
        byId('sampleRate').textContent = state ? (30 / state.every).toFixed(1) + ' FPS at 30 FPS input' : '';
        clear.disabled = slider.disabled = play.disabled = !duration;
        live.disabled = !replay;
        live.textContent = replay ? 'Go live' : 'Live';
        play.textContent = state?.playing ? 'Pause' : 'Play';
        if (!dragging) {
            slider.max = duration;
            slider.value = replay ? state.position : duration;
            byId('offset').textContent = clock(Number(slider.value));
            byId('duration').textContent = clock(duration);
        }
    }

    function reset() {
        channel = state = null;
        dragging = false;
        clearTimeout(timer);
        timer = null;
        render();
    }

    function update(connection, data) {
        channel = connection;
        state = data;
        if (pendingRecord) {
            pendingRecord = false;
            if (!data.enabled) send('record', {enabled: true});
        }
        render();
    }

    function selectView() {
        if (!['video', 'feature1'].includes(menu.value)) return;
        review = menu.value === 'video';
        byId('feature1').classList.toggle('review', review);
        byId('videoOptions').hidden = byId('timeline').hidden = !review;
        master.checked = false;
        if (review) {
            mode.value = 'Control_Through_Server';
            window.liveWebRTC.refresh();
        } else {
            clearTimeout(timer);
            timer = null;
            dragging = false;
            send('live');
        }
        mode.closest('label').hidden = review;
        render();
    }

    menu.addEventListener('change', selectView);
    mode.addEventListener('change', () => { pendingRecord = false; render(); });
    record.addEventListener('change', () => {
        if (mode.value === 'Direct_Control') {
            record.checked = false;
            if (!confirm('Switch to server control and turn off Master mode to record? Recording stops on disconnect.')) return;
            pendingRecord = true;
            master.checked = false;
            mode.value = 'Control_Through_Server';
            window.liveWebRTC.refresh();
        } else {
            send('record', {enabled: record.checked});
        }
        record.disabled = true;
    });
    step.addEventListener('change', () => {
        if (!step.value || !step.reportValidity()) {
            step.value = state?.every ?? 1;
            return;
        }
        send('sample', {every: Number(step.value)});
    });
    clear.addEventListener('click', () => {
        if (confirm('Stop recording and permanently delete all footage for this robot and role?')) send('clear');
    });
    function seek() {
        send('seek', {seconds: Number(slider.value), play: false});
    }
    slider.addEventListener('input', () => {
        dragging = true;
        byId('offset').textContent = clock(Number(slider.value));
        if (!timer) timer = setTimeout(() => { timer = null; seek(); }, 80);
    });
    slider.addEventListener('change', () => {
        clearTimeout(timer);
        timer = null;
        dragging = false;
        seek();
    });
    play.addEventListener('click', () => {
        if (state.playing) return send('pause');
        const restart = state.position == null || state.position >= state.duration;
        send('seek', {seconds: restart ? 0 : state.position, play: true});
    });
    live.addEventListener('click', () => send('live'));
    reset();
    return {reset, update, selectView, reviewing: () => review || state?.position != null,
        selectionChanged() { pendingRecord = false; reset(); }};
}
