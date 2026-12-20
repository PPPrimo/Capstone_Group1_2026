export function initRecordings() {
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
        record.disabled = channel?.readyState !== 'open';
        record.checked = !!state?.enabled;
        status.dataset.active = String(record.checked);
        if (!channel) status.textContent = 'Connect to record';
        else if (record.disabled) status.textContent = 'Recording channel closed';
        else if (!state) status.textContent = 'Ready to record';
        else if (state.error) status.textContent = state.error;
        else if (state.enabled) status.textContent = 'Recording · Stops on disconnect';
        else status.textContent = state.duration === 0 ? 'No recordings' : 'Recording off';
        if (state?.every && document.activeElement !== step) step.value = state.every;
        step.disabled = !state;
        byId('sampleRate').textContent = state?.every ? (30 / state.every).toFixed(1) + ' FPS at 30 FPS input' : '';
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

    function cancelSeek() {
        dragging = false;
        clearTimeout(timer);
        timer = null;
    }

    function update(connection = null, data = null) {
        if (!connection) cancelSeek();
        channel = connection;
        state = data;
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
            cancelSeek();
            send('live');
        }
        mode.closest('label').hidden = review;
        render();
    }

    menu.addEventListener('change', selectView);
    record.addEventListener('change', () => {
        send('record', {enabled: record.checked});
        status.textContent = record.checked ? 'Waiting for recording confirmation' : 'Waiting for stop confirmation';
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
        cancelSeek();
        seek();
    });
    play.addEventListener('click', () => {
        if (state.playing) return send('pause');
        const restart = state.position == null || state.position >= state.duration;
        send('seek', {seconds: restart ? 0 : state.position, play: true});
    });
    live.addEventListener('click', () => send('live'));
    update();
    return {reset: update, update, selectView, reviewing: () => review || state?.position != null};
}
