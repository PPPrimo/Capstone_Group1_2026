export function initRecordings() {
    const el = id => document.getElementById(id);
    const menu = el('featureSelect');
    const record = el('recordVideo');
    const status = el('recordStatus');
    const picker = el('archivePicker');
    const name = el('archiveName');
    const role = el('archiveRole');
    const message = el('archiveStatus');
    const canvas = el('archiveFrame');
    const step = el('frameStep');
    const slider = el('seekVideo');
    const play = el('playVideo');
    const clear = el('clearVideo');
    const endpoint = '/api/webrtc/recordings';
    let channel, socket, timer, serial = 0, review = false, playing = false;
    let catalog = [], lastFrame = -1;
    if (location.hash === '#video') menu.value = 'video';

    // Only the live control page uses the RTC recording toggle.
    function update(connection = null, state = null) {
        channel = connection;
        record.disabled = channel?.readyState !== 'open';
        record.checked = !!state?.enabled;
        status.dataset.active = String(record.checked);
        status.textContent = state?.error || (record.disabled ? 'Connect to record'
            : record.checked ? 'Recording · Stops on disconnect' : 'Recording off');
    }
    record.addEventListener('change', () => {
        channel.send(JSON.stringify({action: 'record', enabled: record.checked}));
        status.textContent = 'Waiting for confirmation';
    });

    function clock(us) {
        const seconds = us / 1e6;
        return [seconds / 3600, seconds / 60 % 60, seconds % 60]
            .map(n => String(Math.floor(n)).padStart(2, '0')).join(':');
    }

    function setPlaying(value) {
        playing = value;
        play.textContent = value ? 'Pause' : 'Play';
    }

    function resetPlayer() {
        clearTimeout(timer);
        serial++;
        setPlaying(false);
        canvas.width = 0;
        slider.max = slider.value = 0;
        el('offset').textContent = el('duration').textContent = clock(0);
        el('sampleRate').textContent = '';
        step.disabled = clear.disabled = slider.disabled = play.disabled = true;
    }

    function seek(run, delay = 0) {
        clearTimeout(timer);
        setPlaying(run);
        lastFrame = -1;
        const request = {action: 'seek', serial: ++serial, offset: Number(slider.value), play: run};
        el('offset').textContent = clock(request.offset);
        timer = setTimeout(() => socket.send(JSON.stringify(request)), delay);
    }

    async function draw(data) {
        const header = new DataView(data);
        const id = header.getUint32(0);
        if (id !== serial) return;
        const offset = Number(header.getBigUint64(4));
        const image = await createImageBitmap(new Blob([data.slice(13)], {type: 'image/jpeg'}));
        if (id === serial && offset > lastFrame) {
            lastFrame = offset;
            canvas.width = image.width;
            canvas.height = image.height;
            canvas.getContext('2d').drawImage(image, 0, 0);
            if (playing) {
                slider.value = offset;
                el('offset').textContent = clock(slider.value);
                setPlaying(!!header.getUint8(12));
            }
        }
        image.close();
    }

    function openArchive() {
        socket?.close();
        resetPlayer();
        message.textContent = 'Opening recordings...';
        const query = new URLSearchParams({name: name.value, role: role.value});
        const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
        const ws = socket = new WebSocket(protocol + '//' + location.host + endpoint + '?' + query);
        ws.binaryType = 'arraybuffer';
        let initial = true;
        ws.onmessage = event => {
            if (socket !== ws) return;
            if (typeof event.data !== 'string') return draw(event.data);
            const state = JSON.parse(event.data);
            if (!state.duration) {
                resetPlayer();
                message.textContent = state.error || 'No recordings';
                return;
            }
            message.textContent = '';
            step.disabled = clear.disabled = slider.disabled = play.disabled = false;
            slider.max = state.duration;
            el('duration').textContent = clock(state.duration);
            if (document.activeElement !== step) step.value = state.every;
            el('sampleRate').textContent = (30 / state.every).toFixed(1) + ' FPS at 30 FPS input';
            if (initial) seek(false);
            initial = false;
        };
        ws.onclose = () => {
            if (socket !== ws) return;
            resetPlayer();
            message.textContent ||= 'Disconnected. Open the recording again.';
        };
    }

    function roles() {
        const values = catalog.filter(([robot]) => robot === name.value).map(([, r]) => r);
        el('archiveRoles').replaceChildren(...values.map(r => new Option(r, r)));
    }

    function selectView() {
        review = menu.value === 'video';
        el('feature1').classList.toggle('review', review);
        for (const item of [picker, canvas, el('videoOptions'), el('timeline')]) item.hidden = !review;
        el('masterMode').checked = false;
        socket?.close();
        socket = null;
        resetPlayer();
        if (!review) return;
        el('tbt').value = 'None';
        window.liveWebRTC.refresh();
        name.value = el('robotName').value || name.value;
        role.value = el('robotRole').value || role.value;
        message.textContent = 'Select or enter a robot and role.';
        if (name.value && role.value) openArchive();
        fetch(endpoint).then(r => r.json()).then(items => {
            catalog = items;
            const names = [...new Set(items.map(([robot]) => robot))];
            el('archiveNames').replaceChildren(...names.map(n => new Option(n, n)));
            roles();
        }).catch(() => { if (!socket) message.textContent = 'Enter a robot and role to open recordings.'; });
    }

    menu.addEventListener('change', selectView);
    picker.addEventListener('input', () => {
        socket?.close();
        socket = null;
        resetPlayer();
        message.textContent = 'Select Open to load recordings.';
        roles();
    });
    picker.addEventListener('submit', event => { event.preventDefault(); openArchive(); });
    slider.addEventListener('input', () => seek(false, 50));
    slider.addEventListener('change', () => seek(false));
    play.addEventListener('click', () => seek(!playing));
    step.addEventListener('change', () => {
        if (!step.value || !step.reportValidity()) return;
        socket.send(JSON.stringify({action: 'stride', every: Number(step.value)}));
        seek(playing);
    });
    clear.addEventListener('click', () => {
        if (!confirm('Permanently delete all footage in the open archive?')) return;
        resetPlayer();
        socket.send(JSON.stringify({action: 'clear'}));
    });
    update();
    return {reset: update, update, selectView, reviewing: () => review};
}
