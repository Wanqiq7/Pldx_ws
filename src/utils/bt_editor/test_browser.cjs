const assert = require('node:assert/strict');
const fs = require('node:fs/promises');
const path = require('node:path');
const { chromium } = require('playwright-core');

const url = 'http://127.0.0.1:8765/bt_editor.html';
const fixture = path.join(__dirname, '../../decision/bt_manager/tree/nav_tree.xml');
const button = (page, name) => page.getByRole('button', { name, exact: true });
const group = (page, name) => page.getByRole('menuitem', { name, exact: true });

async function checkPointerIntent(page, side) {
    const trigger = button(page, '添加节点');
    await trigger.click();
    const flow = group(page, '控制');
    const origin = await flow.boundingBox();
    const sibling = await group(page, '动作').boundingBox();
    await page.mouse.move(origin.x + (side === 'right' ? 20 : origin.width - 20), origin.y + 20);
    const flyout = page.getByRole('menu', { name: '控制', exact: true });
    assert.equal(await flyout.count(), 0, 'hover does not open the submenu immediately');
    await flyout.waitFor();
    assert.equal(await flyout.getAttribute('data-side'), side);

    await page.mouse.move(sibling.x + (side === 'right' ? sibling.width - 20 : 20), sibling.y + 20);
    await page.waitForTimeout(280);
    assert.equal(await flyout.isVisible(), true, 'diagonal travel across a sibling keeps the original menu open');
    assert.equal(await page.getByRole('menu', { name: '动作', exact: true }).count(), 0);
    await flyout.getByRole('menuitem', { name: 'ReactiveSequence' }).hover();
    await page.mouse.move(24, 48);
    assert.equal(await flyout.isVisible(), true, 'submenu stays open during the closing delay');
    await flyout.waitFor({ state: 'detached' });
    await trigger.press('Escape');
    assert.equal(await trigger.getAttribute('aria-expanded'), 'false');
}

async function run() {
    const browser = await chromium.launch({ executablePath: process.env.BT_BROWSER || '/usr/bin/google-chrome' });
    try {
        const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
        const errors = [];
        page.on('pageerror', error => errors.push(error.message));
        await page.goto(url);
        await button(page, 'SentryMainLogic').waitFor();
        const canvas = page.getByRole('main');
        const inspector = page.getByRole('complementary', { name: '属性', exact: true });
        const library = page.getByRole('complementary', { name: '节点库', exact: true });
        const defaultCanvas = await canvas.boundingBox();
        assert.ok((await inspector.boundingBox()).x < defaultCanvas.x);
        assert.equal(await library.count(), 0);
        const libraryButton = button(page, '节点库');
        await libraryButton.press('Enter');
        const firstEntry = library.getByRole('button', { name: 'Sequence', exact: true });
        await firstEntry.waitFor();
        assert.deepEqual(await canvas.boundingBox(), defaultCanvas, 'the floating library does not reflow the canvas');
        await firstEntry.press('Escape');
        assert.equal(await library.count(), 0);
        assert.equal(await libraryButton.evaluate(element => element === document.activeElement), true);
        await button(page, '属性与黑板').click();
        assert.ok((await canvas.boundingBox()).width > defaultCanvas.width);
        await button(page, '属性与黑板').click();

        await checkPointerIntent(page, 'left');
        const alignLeft = await page.addStyleTag({ content: '.canvas-top { justify-content: flex-start; }' });
        await checkPointerIntent(page, 'right');
        await alignLeft.evaluate(element => element.remove());

        const add = button(page, '添加节点');
        await add.press('ArrowDown');
        await page.waitForFunction(() => document.activeElement?.dataset.nodeGroup === 'flow');
        await group(page, '控制').press('ArrowRight');
        const sequence = group(page, 'Sequence');
        await sequence.waitFor();
        assert.equal(await sequence.evaluate(element => element === document.activeElement), true);
        await sequence.press('ArrowLeft');
        await page.waitForFunction(() => document.activeElement?.dataset.nodeGroup === 'flow');
        await group(page, '控制').press('ArrowRight');
        await sequence.press('Enter');
        const sequenceNode = canvas.getByRole('button', { name: 'Sequence', exact: true });
        await sequenceNode.waitFor();
        const nodeName = page.getByRole('textbox', { name: 'name' });
        assert.equal(await nodeName.inputValue(), 'Sequence');
        await nodeName.press('Home');
        await nodeName.press('Delete');
        assert.equal(await nodeName.inputValue(), 'equence', 'Delete edits the focused field instead of removing its node');
        await nodeName.fill('Sequence');

        const startingNode = canvas.getByRole('button', { name: 'SentryMainLogic', exact: true });
        await startingNode.hover();
        await button(page, '从 SentryMainLogic 连线').click();
        await sequenceNode.click();
        assert.equal(await canvas.locator('.canvas-edge').count(), 1);
        await sequenceNode.click();
        await page.keyboard.press('Delete');
        await sequenceNode.waitFor({ state: 'detached', timeout: 2000 });
        assert.equal(await canvas.locator('.canvas-edge').count(), 0, 'Delete also removes the selected node’s connection');
        assert.equal(await startingNode.count(), 1);

        await page.locator('input[accept=".xml"]').setInputFiles(fixture);
        const root = button(page, 'MainReactiveSequence');
        await root.waitFor();
        const before = await canvas.locator('.graph-node').count();
        const expand = button(page, '展开 NavPriorityRoot 的分支');
        await expand.click();
        assert.ok(await canvas.locator('.graph-node').count() > before);
        await button(page, '收起 NavPriorityRoot 的分支').click();
        assert.equal(await canvas.locator('.graph-node').count(), before);
        const [download] = await Promise.all([page.waitForEvent('download'), button(page, '导出 XML').click()]);
        const [original, exported] = await Promise.all([fs.readFile(fixture, 'utf8'), download.path().then(file => fs.readFile(file, 'utf8'))]);
        const shape = text => page.evaluate(xml => {
            const tree = new DOMParser().parseFromString(xml, 'application/xml').querySelector('BehaviorTree');
            const walk = node => [node.tagName, [...node.attributes].map(attr => [attr.name, attr.value]), [...node.children].map(walk)];
            return walk(tree);
        }, text);
        assert.deepEqual(await shape(exported), await shape(original), 'folding must preserve exported nodes, attributes and child order');

        await page.setViewportSize({ width: 390, height: 844 });
        await page.goto(url);
        await add.click();
        await group(page, '条件').click();
        const back = group(page, '返回');
        await back.waitFor();
        await back.click();
        assert.equal(await group(page, '条件').isVisible(), true);
        assert.deepEqual(errors, []);
        console.log('PASS: canvas-first layout, browser menu intent, keyboard deletion, narrow layout, folded XML round trip');
    } finally {
        await browser.close();
    }
}

run().catch(error => { console.error(error); process.exitCode = 1; });
