function historyPlot(id, unit, scale) {
    const plot = document.getElementById(id);
    const [max, current] = plot.querySelectorAll('b');
    const line = plot.querySelector('polyline');
    const samples = [];
    const format = value => value.toFixed(1) + unit;
    let stale;
    return {
        add(value) {
            if (!Number.isFinite(value)) return;
            samples.push(value);
            if (samples.length > 30) samples.shift();
            const peak = Math.max(...samples);
            max.textContent = format(peak);
            current.textContent = format(value);
            const points = samples.map((v, i) =>
                `${(30 - samples.length + i) * 10},${100 - Math.min(scale, Math.max(0, v)) * 100 / scale}`);
            if (points.length === 1) points.push(points[0]);
            line.setAttribute('points', points.join(' '));
            clearTimeout(stale);
            stale = setTimeout(() => { current.textContent = '—'; }, 1000);
        },
        reset() {
            clearTimeout(stale);
            samples.length = 0;
            max.textContent = current.textContent = '—';
            line.removeAttribute('points');
        }
    };
}

// Browser WebRTC implementation, served through the authenticated module route.
export function initLiveWebRTC(CONFIG, { el, toggle, retry, master, calibrate, log, guardMessage, video, recordings }) {
    if (!el || !toggle || !retry || !master || !guardMessage || !video) {
        throw new Error('Missing WebRTC configuration or page elements.');
    }
    const setText = text => { el.textContent = text; };
    toggle.value = 'None';
    retry.checked = true;
    master.checked = false;

    const cpu = historyPlot('cpuPlot', '%', 100);
    const latency = historyPlot('latencyPlot', ' ms', 200);
    let session = null;
    let reconnectTimer = null;
    let reconnectDelay = 500;
    let paused = false;
    let authBlocked = false;
    let guardStatus = null;   // latest collision-guard status from the robot's telemetry
    let guardTime = 0;        // when it arrived (ms)

    function downloadLog(s) {
        if (!s.log) return;
        const { rows, filename } = s.log;
        s.log = null;
        log.checked = false;
        const file = new Blob(rows, { type: 'text/plain;charset=utf-8' });
        const link = document.createElement('a');
        link.href = URL.createObjectURL(file);
        link.download = filename;
        link.click();
        setTimeout(() => URL.revokeObjectURL(link.href), 30000);
    }

    log.onchange = () => {
        if (!log.checked) return downloadLog(session);
        const { robotName, robotRole } = session;
        const stamp = new Date().toISOString().replaceAll(':', '-');
        session.log = {
            filename: `${robotName}_${robotRole}_${stamp}.txt`.replace(/[^a-zA-Z0-9_.-]/g, '_'),
            rows: ['Timestamp_UTC,Robot,Role,CPU_Percent,Latency_ms\r\n'],
            labels: [robotName, robotRole].map(v => '"' + v.replaceAll('"', '""') + '"').join(','),
            start: performance.now(), bucket: -1
        };
    };

    function sendPacket(s, message = null) {
        if (!current(s) || s.channel.readyState !== 'open') return;
        const timestamp = performance.now() / 1000;
        const command = message ? { ...message, timestamp } : { leadState: {}, timestamp };
        s.pendingTimestamps.add(timestamp);
        if (s.pendingTimestamps.size > 128) {
            s.pendingTimestamps.delete(s.pendingTimestamps.values().next().value);
        }
        s.channel.send(JSON.stringify(s.mode === 'Control_Through_Server'
            ? { master_mode: message !== null, command } : command));
        // Every real command postpones the next idle round trip.
        clearTimeout(s.idleTimer);
        s.idleTimer = setTimeout(() => sendPacket(s), 100);
    }

    // Repeat until acknowledged because the live control channel can drop packets.
    function sendCalibration() {
        const s = session;
        if (!current(s) || s.channel?.readyState !== 'open' || !s.calibrationToken) return;
        if (performance.now() - guardTime > 1000) {
            clearInterval(s.calibrationTimer);
            calibrate.disabled = true;
            return;
        }
        sendPacket(s, { calibrate: calibrate.checked, token: s.calibrationToken });
    }

    calibrate.onchange = () => {
        master.checked = false;
        session.calibrationToken = guardStatus.calibrationToken;
        calibrate.disabled = true;
        sendCalibration();
        clearInterval(session.calibrationTimer);
        session.calibrationTimer = setInterval(sendCalibration, 200);
    };

    function enabled() {
        return !recordings.reviewing() && CONFIG.robotName && CONFIG.robotRole && toggle.value !== 'None' && !paused && !authBlocked;
    }

    function current(s) {
        return s !== null && session === s && enabled() && s.mode === toggle.value
            && s.robotName === CONFIG.robotName && s.robotRole === CONFIG.robotRole;
    }

    function whenCurrent(s, handler) {
        return (...args) => { if (current(s)) return handler(...args); };
    }

    function connectionError(s, error) {
        if (!current(s)) return;
        fail(s, error.message, error.retryable === true || error instanceof DOMException);
        if (error.retryable !== true && (error instanceof TypeError || error instanceof ReferenceError || error instanceof SyntaxError)) throw error;
    }

    function stopSession() { 
        clearTimeout(reconnectTimer);
        reconnectTimer = null;
        const old = session;
        session = null;
        if (!old) return;

        downloadLog(old);
        log.disabled = true;
        clearTimeout(old.idleTimer);
        clearInterval(old.calibrationTimer);
        calibrate.checked = false;
        calibrate.disabled = true;
        recordings.reset();
        old.abort.abort();
        clearTimeout(old.deadline);
        clearTimeout(old.disconnectTimer);
        cpu.reset();
        latency.reset();
        guardMessage.textContent = '';
        guardMessage.style.color = '';
        guardStatus = null;
        if (old.ws) {
            old.ws.onclose = null;
            old.ws.onerror = null;
            old.ws.close();
        }
        old.pc?.close();
        for (const track of old.stream.getTracks()) track.stop();
        video.srcObject = null;
    }

    function fail(s, message, retryable = true) { //reviewed
        if (!current(s)) return;
        console.error('WebRTC connection failed:', message);
        stopSession();
        setText(`${message} ${retryable && retry.checked ? 'Reconnecting...' : 'Select a connection to try again.'}`);
        if (!retryable || !enabled() || !retry.checked) return;
        reconnectTimer = setTimeout(
            () => {reconnectTimer = null; connect(s.mode=="Direct_Control");}, 
            reconnectDelay);
        reconnectDelay = Math.min(reconnectDelay * 2, 4000);
    }

    function deadline(s, milliseconds, message) { //reviewed
        clearTimeout(s.deadline);
        s.deadline = setTimeout(() => fail(s, message), milliseconds);
    }

    function waitForIce(s) { //reviewed
        return new Promise((resolve, reject) => {
            const pc = s.pc;
            let timer;

            function finish(error) {
                clearTimeout(timer);
                pc.removeEventListener('icegatheringstatechange', changed);
                s.abort.signal.removeEventListener('abort', aborted);
                if (error) reject(error); else resolve();
            }

            function changed() {
                if (pc.iceGatheringState === 'complete') finish();
            }

            function aborted() { finish(new Error('Connection cancelled')); }

            if (s.abort.signal.aborted) { aborted(); return; }
            if (pc.iceGatheringState === 'complete') { resolve(); return; }

            pc.addEventListener('icegatheringstatechange', changed);
            s.abort.signal.addEventListener('abort', aborted, { once: true });
            timer = setTimeout(() => {
                // Like aiortc, stop waiting for STUN and use available candidates.
                const hasCandidates = /^a=candidate:/m.test(pc.localDescription?.sdp || '');
                if (hasCandidates) console.warn('ICE gathering incomplete; using available candidates.');
                finish(hasCandidates ? undefined : new Error('ICE gathering timed out without candidates'));
            }, 5000);
            changed();
        });
    }

    async function showMessage(s, data) {
        const receivedAt = performance.now();
        if (data instanceof Blob) data = await data.text();
        else if (data instanceof ArrayBuffer) data = new TextDecoder().decode(data);
        if (!current(s)) return;

        const obj = JSON.parse(data);
        cpu.add(obj.cpuLoad);
        const rtt = s.pendingTimestamps.delete(obj.echo_timestamp)
            ? receivedAt - obj.echo_timestamp * 1000 : null;
        if (rtt !== null) latency.add(rtt);
        // Keep one sample per 100 ms window, preferring replies with measured latency.
        if (s.log && receivedAt >= s.log.start) {
            const data = s.log;
            const bucket = Math.floor((receivedAt - data.start) / 100);
            if (bucket !== data.bucket || rtt !== null) {
                if (bucket === data.bucket) data.rows.pop();
                data.bucket = bucket;
                data.rows.push(`${new Date().toISOString()},${data.labels},${obj.cpuLoad ?? ''},${rtt?.toFixed(2) ?? ''}\r\n`);
            }
        }
        guardMessage.textContent = '';
        // Collision guard status from the robot (repeated in every telemetry message).
        guardMessage.style.color = '';
        if (obj.guard) {
            guardStatus = obj.guard;    // the leader lock in leader_serial.js reads this
            guardTime = receivedAt;
            const { calibrationToken, calibrationRequired, calibrating } = obj.guard;
            if (s.calibrationToken && s.calibrationToken !== calibrationToken) {
                clearInterval(s.calibrationTimer);
                s.calibrationToken = null;
                calibrate.checked = false;
            }
            calibrate.disabled = !calibrationToken || ['fault', 'stopped'].includes(obj.guard.state)
                || (s.calibrationToken && calibrate.checked !== calibrating);
            if (calibrationRequired || s.calibrationToken) master.checked = false;
            if (calibrating) {
                guardMessage.textContent = calibrate.checked ? 'Recording — move arm by hand' : 'Locking arm…';
            } else if (calibrate.checked) {
                guardMessage.textContent = 'Preparing — support arm';
            } else if (calibrationRequired) {
                guardMessage.textContent = 'Calibration required — locked. Support arm before enabling Calibrate';
            } else if (obj.guard.calibrationSaved && obj.guard.state === 'holding') {
                guardMessage.textContent = 'Calibration saved — arm locked';
            } else if (obj.guard.state === 'stopped') {
                guardMessage.textContent = `STOPPED: collision on ${obj.guard.joint}. Back the leader off ${obj.guard.back_off_deg}° to resume.`;
                guardMessage.style.color = '#ff8585';
            } else if (obj.guard.state === 'fault') {
                guardMessage.textContent = 'ROBOT FAULT: collision guard stopped (motor bus error).';
                guardMessage.style.color = '#ff8585';
            }
        }

        // setText(JSON.stringify(obj, null, 2));
    }

    function setupChannel(s, channel) { //reviewed
        //setup the call back functions related to a channel (this is where the recieved data got used, right now it only displays them)
        channel.binaryType = 'arraybuffer';
        channel.onopen = whenCurrent(s, () => {
            setText('DataChannel open. Waiting for data...');
            if (channel === s.channel) {
                log.disabled = false;
                sendPacket(s);
            }
        });
        channel.onmessage = whenCurrent(s, event => {
            showMessage(s, event.data).catch(error => connectionError(s, error));
        });
        channel.onclose = () => fail(s, 'DataChannel closed.');
        channel.onerror = event => fail(s, event.error?.message || 'DataChannel failed.');
    }

    function attachVideo(s, track) { //reviewed
        if (track.kind !== 'video') return;
        video.controls = true;
        s.stream.addTrack(track);
        video.srcObject = s.stream;
        video.play().catch(error => {
            if (error.name !== 'NotAllowedError') throw error;
            if (current(s)) setText('Video received. Press Play to display it.');
        });
        track.addEventListener('ended', () => fail(s, 'Robot video ended.'), { once: true });
    }

    async function connect(directControl = false) {  //reviewed
        //creates an offer and recieves an answer, establish the connection in the end
        const mode = directControl ? 'Direct_Control' : 'Control_Through_Server';
        if (!enabled() || session) return;
        const s = {
            mode,
            robotName: CONFIG.robotName,
            robotRole: CONFIG.robotRole,
            pc: null,
            ws: null,
            pendingTimestamps: new Set(),
            abort: new AbortController(),
            stream: new MediaStream(),
            answerReceived: false
        };
        session = s;

        try {
            deadline(s, 10000, 'Fetching connection settings timed out.');
            setText('Fetching connection settings...');
            const response = await fetch('/api/webrtc/ice-servers', {
                credentials: 'same-origin',
                cache: 'no-store',
                signal: s.abort.signal
            }).catch(error => { error.retryable = true; throw error; });
            if (!current(s)) return;
            if (response.status === 401 || response.status === 403) {
                authBlocked = true;
                stopSession();
                setText('Unauthorized. Log in, then refresh the page.');
                return;
            }
            if (!response.ok) throw new Error(`Cannot fetch connection settings (HTTP ${response.status}).`);
            const settings = await response.json();
            if (!current(s)) return;
            if (!Array.isArray(settings.iceServers) || !settings.iceServers.length) {
                throw new Error('Invalid connection settings.');
            }
            const pc = s.pc = new RTCPeerConnection({ iceServers: settings.iceServers });
            pc.addTransceiver('video', { direction: 'recvonly' });
            //ensures creation of teleop channel
            s.channel = pc.createDataChannel('teleop', { ordered: false, maxRetransmits: 0 });
            setupChannel(s, s.channel);
            const channel = pc.createDataChannel('recordings', { ordered: true });
            channel.onopen = whenCurrent(s, () => recordings.update(channel));
            channel.onmessage = whenCurrent(s, event => recordings.update(channel, JSON.parse(event.data)));
            channel.onclose = whenCurrent(s, () => recordings.update(channel));
            //also handles additional channel if remote peer's offer contained it
            pc.ondatachannel = whenCurrent(s, event => setupChannel(s, event.channel));
            pc.ontrack = whenCurrent(s, event => attachVideo(s, event.track));
            pc.onconnectionstatechange = whenCurrent(s, () => {
                if (pc.connectionState === 'connected') {
                    clearTimeout(s.deadline);
                    clearTimeout(s.disconnectTimer);
                    s.disconnectTimer = null;
                    s.deadline = null;
                    reconnectDelay = 500;
                    retry.checked = false;
                    setText('RTC connected.');
                } else if (pc.connectionState === 'disconnected') {
                    setText('RTC interrupted. Waiting for recovery...');
                    if (!s.disconnectTimer) s.disconnectTimer = setTimeout(() => fail(s, 'RTC recovery timed out.'), 1000);
                } else if (pc.connectionState === 'failed' || pc.connectionState === 'closed') {
                    fail(s, 'RTC connection ended.');
                }
            });

            deadline(s, 20000, 'Offer creation timed out.');
            setText('Creating offer and gathering ICE candidates...');
            await pc.setLocalDescription(await pc.createOffer());
            await waitForIce(s);
            if (!current(s)) return;

            // Gather ICE before opening signaling to avoid the server's offer-receive timeout.
            const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
            const path = `/api/webrtc/client/offer/${encodeURIComponent(s.robotName)}/${encodeURIComponent(s.robotRole)}`;
            const requestId = Array.from(crypto.getRandomValues(new Uint8Array(16)), b => b.toString(16).padStart(2, '0')).join('');
            const ws = s.ws = new WebSocket(`${protocol}//${location.host}${path}`);

            deadline(s, 40000, 'Signaling timed out.');
            ws.onopen = whenCurrent(s, () => {
                ws.send(JSON.stringify({
                        type: 'offer', 
                        sdp: pc.localDescription.sdp, 
                        request_id: requestId,
                        direct_control: directControl,
                        robot_name: s.robotName,
                        robot_role: s.robotRole
                }));
                setText('Offer sent. Waiting for server answer...');
            });

            ws.onmessage = whenCurrent(s, async event => {
                try {
                    const msg = JSON.parse(event.data);
                    if (msg.type === 'error') { fail(s, msg.error, msg.retryable === true); return; }
                    if (msg.type !== 'answer' || typeof msg.sdp !== 'string') throw new Error('Invalid server answer');
                    if (msg.request_id !== undefined && msg.request_id !== requestId) throw new Error('Answer request ID mismatch');
                    if (s.answerReceived) return;

                    s.answerReceived = true;
                    await pc.setRemoteDescription({ type: 'answer', sdp: msg.sdp });
                    if (!current(s)) return;

                    if (pc.connectionState !== 'connected') deadline(s, 30000, 'RTC connection timed out.');
                    else clearTimeout(s.deadline);
                    if (ws.readyState === WebSocket.OPEN) ws.close(1000);
                } catch (error) { connectionError(s, error); }
            });

            ws.onclose = whenCurrent(s, event => {
                if (event.code === 4401 || event.code === 4403) {
                    authBlocked = true;
                    stopSession();
                    setText('Unauthorized. Log in, then refresh the page.');
                } else if (!s.answerReceived) {
                    fail(s, 'Signaling closed before receiving an answer.');
                }
            });

            // A signaling error after the answer does not close the RTC connection.
            ws.onerror = () => {
                if (current(s) && !s.answerReceived) fail(s, 'Signaling connection failed.');
            };
        } catch (error) { connectionError(s, error); }
    }

    function syncMode() { //reviewed
        //upon each call, checks for connection state
        if (current(session)) return; //checks if the existing connection is correct
        stopSession();
        reconnectDelay = 500;
        if (toggle.value === 'None') {
            setText('No connection selected.');
            return;
        }
        if (enabled()) connect(toggle.value === 'Direct_Control');
        else setText('Select a connected robot and role.');
    }

    window.liveWebRTC = {
        refresh: syncMode,
        guardStatus() {
            // The robot's latest collision-guard status, or null if none arrived in the last second
            // (then the leader lock unlocks; the robot still holds its own stop).
            if (guardStatus === null || performance.now() - guardTime > 1000) {
                return null;
            }
            return guardStatus;
        },
        sendControl(message) {
            const s = session;
            if (guardStatus?.calibrationRequired || s?.calibrationToken || recordings.reviewing() || !master.checked || !current(s) || s.channel?.readyState !== 'open') return false;
            sendPacket(s, message);
            return true;
        }
    };

    toggle.addEventListener('change', syncMode);
    toggle.addEventListener('input', syncMode);
    retry.addEventListener('change', () => {
        clearTimeout(reconnectTimer);
        reconnectTimer = null;
        if (retry.checked) syncMode();
    });
    window.addEventListener('pageshow', () => { paused = false; syncMode(); });
    syncMode();

    const cleanup = () => { paused = true; stopSession(); };
    window.addEventListener('beforeunload', cleanup);
    window.addEventListener('pagehide', cleanup);
}
