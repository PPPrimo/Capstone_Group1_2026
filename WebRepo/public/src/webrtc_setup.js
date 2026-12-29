import { initLiveWebRTC } from '/api/webrtc/live_webrtc.js?v=20261228-1';
import { initSerialLeader } from './leader_serial.js?v=20261217-1';
import { initRecordings } from './recordings.js?v=20261225-1';

const CONFIG = {
    robotName: '',
    robotRole: '',
};

function init() {
    const recordings = initRecordings();
    initLiveWebRTC(CONFIG, {
        recordings,
        el: document.getElementById('liveData'),
        toggle: document.getElementById('tbt'),
        retry: document.getElementById('retryConnection'),
        calibrate: document.getElementById('calibrateArm'),
        master: document.getElementById('masterMode'),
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
        if (!recordings.reviewing() && CONFIG.robotName && mode.value === 'None') {
            mode.value = 'Direct_Control';
            window.liveWebRTC.refresh();
        }
    });
    let robots = [];
    let socket = null;
    let reconnectTimer = null;
    let reconnectDelay = 500;
    let paused = false;

    function fill(select, values, placeholder) {
        const selected = select.value;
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
        if (!recordings.reviewing() && changed && connected && leader.connected() && mode.value === 'None') mode.value = 'Direct_Control';
        status.textContent = robot ? {
            connected: 'Connected', lost: 'Lost — waiting for recovery...', confirmed_lost: 'Confirmed lost'
        }[robot.status] : (robots.length ? 'Select a robot and role.' : 'Waiting for a robot to connect...');
        if (changed) {
            recordings.reset();
            window.liveWebRTC.refresh();
        }
    }

    function updateRoles() {
        fill(role, robots.filter(robot => robot.robot_name === name.value).map(robot => robot.robot_role), 'Select role');
        selectionChanged();
    }

    function connectStatus() {
        if (paused || socket || recordings.reviewing()) return;
        const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
        socket = new WebSocket(`${protocol}//${location.host}/api/webrtc/robots`);
        socket.onmessage = event => {
            const message = JSON.parse(event.data);
            robots = message.robots;
            reconnectDelay = 500;
            fill(name, [...new Set(robots.map(robot => robot.robot_name))].sort(), 'Select robot');
            updateRoles();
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
        if (recordings.reviewing()) socket?.close();
        else connectStatus();
    });
    name.addEventListener('change', updateRoles);
    role.addEventListener('change', selectionChanged);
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
