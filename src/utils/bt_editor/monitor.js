globalThis.BTMonitor = (() => {
    const storageKey = 'bt-editor.monitor.sessions.v1';
    const connectPhases = { off: '未连接', connecting: '连接中', live: '已连接', lost: '已断开 · 重连中', invalid: '地址或端口无效' };
    const labels = {
        ...connectPhases, idle: '空闲', running: '运行中', success: '成功', failure: '失败',
        skipped: '已跳过', ended: '结束监控', restored: '重新连接', replaced: '运行树已更换',
    };
    const dimensions = { width: 208, height: 56, cross: 232, depth: 104 };
    const runtimeStates = ['idle', 'running', 'success', 'failure', 'skipped'];
    const nodeIcons = { Control: 'Hierarchy', Decorator: 'RefreshCw', Condition: 'HelpCircle', Action: 'Play', SubTree: 'Folder' };

    function observe(previous, codes) {
        const nodes = {};
        for (const [uid, code] of Object.entries(codes)) {
            const actual = runtimeStates[code] || 'idle';
            const last = actual === 'success' || actual === 'failure' ? actual
                : code === 12 ? 'success' : code === 13 ? 'failure'
                : actual === 'running' || code === 11 ? null : previous[uid]?.last || null;
            nodes[uid] = { actual, last };
        }
        return nodes;
    }

    function result(sample) {
        return sample?.actual === 'running' ? 'running' : sample?.last || '';
    }

    function statusText(sample) {
        if (!sample) return '—';
        const { actual, last } = sample;
        return last && last !== actual ? `上次${labels[last]} · 当前${labels[actual]}` : labels[actual];
    }

    function graph(tree, collapsed, compact) {
        const nodes = [], children = new Map();
        const size = compact ? { width: 168, height: 56, cross: 80, depth: 208 } : dimensions;
        for (const node of tree?.nodes || []) {
            if (!children.has(node.parent)) children.set(node.parent, []);
            children.get(node.parent).push(node);
        }
        let nextColumn = 0;
        let rows = 0;
        function visit(node, depth, parent) {
            const branches = children.get(node.uid) || [];
            const item = { ...node, branch: !!branches.length, parent };
            nodes.push(item);
            rows = Math.max(rows, depth + 1);
            let position;
            if (branches.length && !collapsed.has(node.uid)) {
                const positions = branches.map(child => visit(child, depth + 1, item));
                position = (positions[0] + positions.at(-1)) / 2;
            } else {
                position = nextColumn++ * size.cross;
            }
            const level = depth * size.depth;
            item.x = compact ? level : position;
            item.y = compact ? position : level;
            return position;
        }
        for (const root of children.get(null) || []) visit(root, 0, null);
        return {
            nodes,
            width: Math.max(0, compact ? rows - 1 : nextColumn - 1) * (compact ? size.depth : size.cross) + size.width,
            height: Math.max(0, compact ? nextColumn - 1 : rows - 1) * (compact ? size.cross : size.depth) + size.height,
            size,
        };
    }

    function initialCollapse(tree, compact) {
        const depths = new Map([[null, -1]]), branches = new Map(), collapsed = new Set();
        for (const node of tree?.nodes || []) {
            depths.set(node.uid, depths.get(node.parent) + 1);
            branches.set(node.parent, (branches.get(node.parent) || 0) + 1);
        }
        for (const [uid, count] of branches) {
            const depth = depths.get(uid);
            if (depth >= 2 || (depth === 1 && (compact || count > 5))) collapsed.add(uid);
        }
        return collapsed;
    }

    function readLogs() {
        const data = JSON.parse(localStorage.getItem(storageKey) || '[]');
        return Array.isArray(data) ? data.filter(log => log?.id && Array.isArray(log.events)).slice(0, 20) : [];
    }

    function useLiveMonitor(enabled) {
        const { useEffect, useRef, useState } = React;
        const active = useRef(null);
        const [feed, setFeed] = useState({ phase: 'off', tree: null, nodes: {} });
        const [storageAvailable, setStorageAvailable] = useState(true);
        const [logs, setLogs] = useState(() => {
            try { return readLogs(); } catch { return []; }
        });

        function record(session, events, endedAt = null) {
            const log = session.log;
            const all = log.events.concat(events);
            const updated = { ...log, events: all.slice(-300), dropped: log.dropped + Math.max(0, all.length - 300), endedAt };
            session.log = updated;
            try {
                const saved = [updated, ...readLogs().filter(item => item.id !== log.id)].slice(0, 20);
                saved.sort((left, right) => right.startedAt - left.startedAt);
                localStorage.setItem(storageKey, JSON.stringify(saved));
                setLogs(saved);
                setStorageAvailable(true);
            } catch {
                setStorageAvailable(false);
                setLogs(items => [updated, ...items.filter(item => item.id !== log.id)].slice(0, 20));
            }
        }

        function stop() {
            const session = active.current;
            if (!session) return;
            active.current = null;
            clearTimeout(session.retry);
            session.socket?.close();
            const time = Date.now();
            record(session, [{ time, kind: 'ended', subject: session.log.target }], time);
            setFeed(current => ({ ...current, phase: 'off', nodes: {} }));
        }

        useEffect(() => {
            if (!enabled) stop();
        }, [enabled]);
        useEffect(() => {
            window.addEventListener('pagehide', stop);
            return () => { window.removeEventListener('pagehide', stop); stop(); };
        }, []);

        function start(target, label) {
            stop();
            const time = Date.now();
            const id = globalThis.crypto.randomUUID();
            const session = { log: { id, target: label, startedAt: time, endedAt: null, dropped: 0, events: [] },
                phase: 'connecting', tree: null, shown: {}, observed: {}, retry: null, socket: null };
            active.current = session;
            record(session, [{ time, kind: 'connecting', subject: label }]);
            setFeed({ phase: 'connecting', tree: null, nodes: {} });

            function publish() {
                setFeed({ phase: session.phase, tree: session.tree, nodes: session.shown });
            }

            function markLost() {
                if (session.phase === 'lost') return;
                session.phase = 'lost';
                session.shown = {};
                record(session, [{ time: Date.now(), kind: 'lost', subject: label }]);
                publish();
            }

            function open() {
                if (active.current !== session) return;
                const socket = new WebSocket(`ws://${location.host}/monitor`);
                session.socket = socket;
                socket.onopen = () => {
                    if (active.current === session) socket.send(JSON.stringify(target));
                };
                socket.onmessage = event => {
                    if (active.current !== session) return;
                    const message = JSON.parse(event.data);
                    if (message.type === 'disconnected') { markLost(); return; }
                    const now = Date.now();
                    const events = [];
                    if (message.type === 'tree') {
                        const previous = session.tree;
                        if (previous?.id !== message.id) {
                            session.observed = {};
                            session.shown = {};
                        }
                        session.tree = { id: message.id, trees: message.trees };
                        session.names = new Map(message.trees.flatMap(tree => tree.nodes.map(node => [String(node.uid), node.name])));
                        events.push({ time: now, kind: previous ? previous.id === message.id ? 'restored' : 'replaced' : 'live', subject: label });
                        session.phase = 'live';
                    }
                    if (session.phase !== 'live' || session.tree.id !== message.id) return;
                    const observed = observe(session.observed, message.states);
                    for (const [uid, sample] of Object.entries(observed)) {
                        const old = session.observed[uid];
                        const fresh = sample.last && sample.last !== old?.last;
                        const actual = sample.actual !== (old?.actual || 'idle') ? sample.actual : '';
                        const kind = fresh ? sample.last : actual;
                        if (kind) events.push({ time: now, kind, uid, tree: message.id, subject: session.names.get(uid) });
                    }
                    session.observed = observed;
                    session.shown = observe(session.shown, message.states);
                    if (events.length) record(session, events);
                    publish();
                };
                socket.onclose = event => {
                    if (active.current !== session) return;
                    if (event.code === 1008) {
                        stop();
                        setFeed(current => ({ ...current, phase: 'invalid' }));
                        return;
                    }
                    markLost();
                    session.retry = setTimeout(open, 1200);
                };
            }
            open();
            return id;
        }

        return { ...feed, logs, storageAvailable, start, stop };
    }

    return { connectPhases, labels, nodeIcons, statusText, result, graph, initialCollapse, useLiveMonitor };
})();
