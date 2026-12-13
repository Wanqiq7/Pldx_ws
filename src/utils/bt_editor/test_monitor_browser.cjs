const assert = require('node:assert/strict');
const fs = require('node:fs/promises');
const path = require('node:path');
const { chromium } = require('playwright-core');

const origin = process.env.BT_MONITOR_ORIGIN || 'http://127.0.0.1:8790';
const screenshotDir = process.env.BT_MONITOR_SCREENSHOTS;
const label = (page, name) => page.getByRole('button', { name, exact: true });
const frame = {
    type: 'tree', id: 'publisher-1', trees: [
        { name: 'MainTree', path: '', nodes: [
            { uid: 1, name: '任务决策', parent: null, kind: 'Control' },
            { uid: 2, name: '导航条件检查', parent: 1, kind: 'Condition' },
            { uid: 3, name: '目标点可用性', parent: 1, kind: 'Condition' },
            { uid: 4, name: '导航子树', parent: 1, kind: 'SubTree', tree: 1 },
        ] },
        { name: 'Navigation', path: 'Navigation::4', nodes: [{ uid: 5, name: '跟踪路径', parent: null, kind: 'Action' }] },
    ],
    states: { 1: 0, 2: 12, 3: 13, 4: 1, 5: 1 },
};

async function paint(page, expected) {
    await page.waitForFunction(colors => colors.every(([uid, result, background]) => {
        const node = document.querySelector(`.monitor-node[data-uid="${uid}"]`);
        return node?.dataset.result === result && (!background || getComputedStyle(node).backgroundColor === background);
    }), expected);
}

async function run() {
    const browser = await chromium.launch({ executablePath: process.env.BT_BROWSER || '/usr/bin/google-chrome' });
    try {
        const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
        const errors = [];
        const sockets = [];
        page.on('pageerror', error => errors.push(error.message));
        await page.routeWebSocket('**/monitor', socket => {
            sockets.push(socket);
            socket.onMessage(target => {
                assert.deepEqual(JSON.parse(target), { host: '127.0.0.1', port: 1667 });
                socket.send(JSON.stringify(frame));
            });
        });
        await page.goto(origin);
        await label(page, 'SentryMainLogic').click();
        await label(page, '实时监控').click();
        assert.equal(await page.locator('#monitor-logs').count(), 0);
        await label(page, '连接').click();
        const colors = [[2, 'success', 'rgb(164, 213, 178)'], [3, 'failure', 'rgb(239, 174, 178)'], [4, 'running', 'rgb(194, 215, 236)']];
        await paint(page, colors);
        await label(page, '导航条件检查').click();
        assert.equal(await page.getByText('上次成功 · 当前空闲').isVisible(), true);
        await page.keyboard.press('Delete');
        await label(page, '日志').click();
        const rows = page.locator('#monitor-logs tbody tr');
        const before = await rows.count();
        const send = payload => sockets.at(-1).send(JSON.stringify(payload));
        send({ type: 'status', id: frame.id, states: frame.states });
        await page.waitForTimeout(1100);
        assert.equal(await rows.count(), before);
        await paint(page, colors);
        if (screenshotDir) await page.screenshot({ path: path.join(screenshotDir, 'bt-editor-monitor-desktop.png') });
        await label(page, '导航子树').click();
        await label(page, '打开子树').click();
        await label(page, '跟踪路径').waitFor();
        await page.getByLabel('运行树实例').selectOption('0');
        send({ type: 'status', id: frame.id, states: { ...frame.states, 2: 1 } });
        await paint(page, [[2, 'running']]);
        send({ type: 'status', id: frame.id, states: { ...frame.states, 2: 11 } });
        await paint(page, [[2, '']]);
        send({ type: 'disconnected' });
        await page.locator('.monitor-phase[data-phase="lost"]').waitFor();
        await paint(page, [[2, ''], [3, ''], [4, '']]);
        send({ ...frame, id: 'publisher-2' });
        await paint(page, colors);
        assert.equal(await page.getByLabel('日志会话').locator('option').count(), 1);
        await page.getByText('运行树已更换', { exact: true }).waitFor();
        const downloadEvent = page.waitForEvent('download');
        await label(page, '导出 JSON').click();
        const download = await downloadEvent;
        const log = JSON.parse(await fs.readFile(await download.path(), 'utf8'));
        assert.ok(log.events.some(event => event.kind === 'failure'));
        assert.ok(log.events.some(event => event.kind === 'lost'));
        await label(page, '编辑').click();
        assert.equal(await label(page, 'SentryMainLogic').isVisible(), true, 'Delete in monitor must not affect the draft');
        await label(page, '实时监控').click();
        assert.equal(await label(page, '连接').isVisible(), true, 'returning to monitor does not reconnect');
        await page.reload();
        await label(page, '实时监控').click();
        await label(page, '日志').click();
        assert.equal(await page.getByLabel('日志会话').locator('option').count(), 1);
        await page.getByText('结束监控', { exact: true }).waitFor();
        await page.setViewportSize({ width: 390, height: 844 });
        await label(page, '连接').click();
        await paint(page, colors);
        await label(page, '适应画布').click();
        assert.equal(await page.evaluate(() => document.documentElement.scrollWidth), 390);
        if (screenshotDir) await page.screenshot({ path: path.join(screenshotDir, 'bt-editor-monitor-narrow.png') });
        assert.deepEqual(errors, []);
        console.log('PASS: fill colors, status retention, read-only canvas, subtree, reconnect, session history and export');
    } finally {
        await browser.close();
    }
}

run().catch(error => { console.error(error); process.exitCode = 1; });
