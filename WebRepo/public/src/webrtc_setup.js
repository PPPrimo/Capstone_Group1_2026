import { initLiveWebRTC } from '/api/webrtc/live_webrtc.js?v=20270101-1';
import { initSerialLeader } from './leader_serial.js?v=20261217-1';
import { initRecordings } from './recordings.js?v=20261229-2';

const CONFIG = {
    robotName: '',
    robotRole: '',
};

function init() {
    // Give both plots the width available in the narrower toolbar.
    const metrics = [...document.querySelectorAll('.metric-space')];
    const alignPlots = new ResizeObserver(() => {
        const width = Math.min(...metrics.map(metric => metric.getBoundingClientRect().width));
        document.getElementById('feature1').style.setProperty('--metric-width', width + 'px');
    });
    metrics.forEach(metric => alignPlots.observe(metric));

    const recordings = initRecordings();
    initLiveWebRTC(CONFIG, {
        recordings,
        el: document.getElementById('liveData'),
        toggle: document.getElementById('tbt'),
        retry: document.getElementById('retryConnection'),
        calibrate: document.getElementById('calibrateArm'),
        master: document.getElementById('masterMode'),
        log: document.getElementById('logTelemetry'),
        guardMessage: document.getElementById('guardMessage'),
        video: document.getElementById('remoteVideo')
    });

    recordings.selectView();
    const name = document.getElementById('robotName');
    const role = document.getElementById('robotRole');
    const status = document.getElementById('robotStatus');
    const mode = document.getElementById('tbt');
    const master = document.getElementById('masterMode');
    const leader = initSerialLeader(() => {
        if (!recordings.reviewing() && CONFIG.robotName && mode.value === 'None' && favorite(mode) !== 'None') {
            mode.value = 'Direct_Control';
            updateStars();
            window.liveWebRTC.refresh();
        }
    });
    // Only restore defaults until the user makes a selection in this session.
    let account = null;
    let restoreName = true, restoreRole = true;
    const fields = [name, role, mode];
    const key = field => JSON.stringify(['teleop.default', account, field.id, field === role ? name.value : '']);
    function favorite(field) {
        if (!account) return null;
        try { return localStorage.getItem(key(field)); }
        catch { return null; }
    }
    function updateStars() {
        for (const field of fields) {
            const star = field.parentElement.querySelector('.favorite');
            const selected = !!field.value && favorite(field) === field.value;
            const label = field.labels[0].textContent.replace(':', '').toLowerCase();
            star.textContent = selected ? '★' : '☆';
            star.setAttribute('aria-pressed', String(selected));
            star.title = selected ? `Clear default ${label}` : `Set default ${label} on this browser`;
            if (!account) star.title = 'Retry loading your account';
            else if (!field.value) star.title = `Select a ${label} first`;
            star.setAttribute('aria-label', star.title);
        }
    }
    for (const field of fields) {
        field.parentElement.querySelector('.favorite').onclick = async () => {
            if (!field.value) {
                status.textContent = `Select a ${field.labels[0].textContent.toLowerCase()} first.`;
                field.focus();
                return;
            }
            if (!account) {
                await identity;
                if (!account) account = await loadAccount();
                if (!account) {
                    status.textContent = 'Could not identify your account. Sign in again to save defaults.';
                    return;
                }
            }
            try {
                if (favorite(field) === field.value) localStorage.removeItem(key(field));
                else localStorage.setItem(key(field), field.value);
                updateStars();
                const action = favorite(field) === field.value ? 'Saved' : 'Cleared';
                status.textContent = `${action} default for ${field.labels[0].textContent.replace(':', '')}.`;
            } catch {
                status.textContent = 'Browser storage unavailable. Default not saved.';
            }
        };
    }
    updateStars();
    async function loadAccount() {
        try {
            const response = await fetch('/api/me', {cache: 'no-store'});
            if (!response.ok) return null;
            const profile = await response.json();
            // Earlier /api/me responses only identify the user by email.
            return profile.id || profile.email || null;
        } catch {
            return null;
        }
    }

    const identity = loadAccount().then(user => {
        account = user;
        if (account && !recordings.reviewing()) mode.value = favorite(mode) || 'None';
        updateStars();
    });
    let robots = [];
    let socket = null;
    let reconnectTimer = null;
    let reconnectDelay = 500;
    let paused = false;

    function fill(select, values, placeholder, restore) {
        const selected = restore ? favorite(select) || select.value : select.value;
        select.replaceChildren(new Option(placeholder, ''), ...values.map(value => new Option(value, value)));
        select.value = values.includes(selected) ? selected : '';
        select.disabled = values.length === 0;
    }

    function selectionChanged() {
        const robot = robots.find(robot => robot.robot_name === name.value && robot.robot_role === role.value);
        const connected = robot?.status === 'connected';
        const previousName = CONFIG.robotName;
        const previousRole = CONFIG.robotRole;
        CONFIG.robotName = connected ? name.value : '';
        CONFIG.robotRole = connected ? role.value : '';
        const changed = CONFIG.robotName !== previousName || CONFIG.robotRole !== previousRole;
        mode.disabled = master.disabled = !connected;
        if (!connected) master.checked = false;
        if (!recordings.reviewing() && changed && connected && leader.connected() && mode.value === 'None' && favorite(mode) !== 'None') {
            mode.value = 'Direct_Control';
        }
        updateStars();
        status.textContent = robot ? {
            connected: 'Connected', lost: 'Lost — waiting for recovery...', confirmed_lost: 'Confirmed lost'
        }[robot.status] : (robots.length ? 'Select a robot and role.' : 'Waiting for a robot to connect...');
        if (changed) {
            recordings.reset();
            window.liveWebRTC.refresh();
        }
    }

    function updateRoles() {
        fill(role, robots.filter(robot => robot.robot_name === name.value).map(robot => robot.robot_role), 'Select role', restoreRole);
        selectionChanged();
    }

    function connectStatus() {
        if (paused || socket || recordings.reviewing()) return;
        const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
        socket = new WebSocket(`${protocol}//${location.host}/api/webrtc/robots`);
        const connection = socket;
        socket.onmessage = async event => {
            await identity;
            if (connection !== socket) return;
            const message = JSON.parse(event.data);
            robots = message.robots;
            reconnectDelay = 500;
            fill(name, [...new Set(robots.map(robot => robot.robot_name))].sort(), 'Select robot', restoreName);
            updateRoles();
            if (!account) status.textContent = "Sign in again to save defaults.";
        };
        socket.onclose = event => {
            socket = null;
            if (paused) return;
            if (event.code === 4401 || event.code === 4403) {
                status.textContent = 'Log in again to view your robots.';
                return;
            }
            status.textContent = 'Robot list disconnected. Reconnecting...';
            reconnectTimer = setTimeout(connectStatus, reconnectDelay);
            reconnectDelay = Math.min(reconnectDelay * 2, 4000);
        };
    }

    document.getElementById('featureSelect').addEventListener('change', () => {
        updateStars();
        if (recordings.reviewing()) socket?.close();
        else connectStatus();
    });
    name.addEventListener('change', () => {
        restoreName = false;
        restoreRole = true;
        role.value = '';
        updateRoles();
    });
    role.addEventListener('change', () => {
        restoreRole = false;
        selectionChanged();
    });
    mode.addEventListener('change', updateStars);
    window.addEventListener('pagehide', () => {
        paused = true;
        clearTimeout(reconnectTimer);
        socket?.close();
    });
    window.addEventListener('pageshow', () => { paused = false; connectStatus(); });
    connectStatus();
}

if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init, { once: true });
else init();
