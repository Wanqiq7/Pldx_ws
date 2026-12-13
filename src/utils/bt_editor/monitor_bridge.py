import argparse
import asyncio
import ipaddress
import re
import secrets
import struct
from pathlib import Path
from xml.etree import ElementTree

import zmq.asyncio
from aiohttp import WSMsgType, web


ASSETS = frozenset((
    'bt_editor.html', 'editor.css', 'monitor.css', 'monitor.js',
    'reicon-outlines.js', 'reicon-chevron.svg',
))
DIRECTORY = Path(__file__).resolve().parent
MAX_FRAME = 4 * 1024 * 1024
CONTEXT = web.AppKey('zmq', zmq.asyncio.Context)
WEB_PORT = web.AppKey('port', int)


def target_endpoint(target):
    if not isinstance(target, dict):
        raise ValueError('invalid target')
    host = target.get('host')
    port = target.get('port')
    if not isinstance(host, str) or not host or len(host) > 253 or '%' in host:
        raise ValueError('invalid host')
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError('invalid port')
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        label = r'[a-zA-Z0-9](?:[a-zA-Z0-9-]{0,61}[a-zA-Z0-9])?'
        if not re.fullmatch(rf'{label}(?:\.{label})*', host):
            raise ValueError('invalid host') from None
    else:
        host = f'[{address}]' if address.version == 6 else str(address)
    return f'tcp://{host}:{port}'


def parse_tree(payload):
    if b'<!DOCTYPE' in payload or b'<!ENTITY' in payload:
        raise ValueError('unexpected XML declaration')
    document = ElementTree.fromstring(payload.decode('utf-8'))
    if document.tag != 'root':
        raise ValueError('missing tree root')
    models = {
        node.get('ID'): node.tag for node in document.findall('./TreeNodesModel/*')
    }
    trees, paths, names = [], {}, {}
    for tree in document.findall('BehaviorTree'):
        name, path = tree.attrib['ID'], tree.attrib['_fullpath']
        if len(tree) != 1 or path in paths:
            raise ValueError('invalid tree instance')
        paths[path] = len(trees)
        trees.append({'name': name, 'path': path, 'nodes': []})

        stack = [(tree[0], None)]
        while stack:
            node, parent = stack.pop()
            uid = int(node.attrib['_uid'])
            if not 0 <= uid <= 65535 or uid in names:
                raise ValueError('invalid node uid')
            label = node.get('name') or node.get('ID') or node.tag
            names[uid] = label
            trees[-1]['nodes'].append({
                'uid': uid, 'parent': parent, 'name': label, 'type': node.tag,
                'kind': models.get(node.tag),
                **({'subtree': node.attrib['ID'], 'nodePath': node.get('_fullpath', '')}
                   if node.tag == 'SubTree' else {}),
            })
            stack.extend((child, uid) for child in reversed(node))

    if not trees:
        raise ValueError('missing tree instances')
    for tree in trees:
        for node in tree['nodes']:
            if 'subtree' not in node:
                continue
            reference, node_path = node.pop('subtree'), node.pop('nodePath')
            prefix = f"{tree['path']}/" if tree['path'] else ''
            generated = f"{prefix}{reference}::{node['uid']}"
            instance = paths.get(generated, paths.get(node_path))
            if instance not in (None, 0) and trees[instance]['name'] == reference:
                node['tree'] = instance
    return trees, set(names)


def parse_status(payload, uids):
    if len(payload) != 3 * len(uids):
        raise ValueError('invalid status size')
    status = dict(struct.iter_unpack('<HB', payload))
    if status.keys() != uids:
        raise ValueError('status does not match tree')
    return status


class GrootReader:
    def __init__(self, context, endpoint):
        self.socket = context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.setsockopt(zmq.IPV6, 1)
        self.socket.setsockopt(zmq.MAXMSGSIZE, MAX_FRAME)
        try:
            self.socket.connect(endpoint)
        except zmq.ZMQError:
            self.close()
            raise

    async def _read(self, request_type):
        request = b'\x02' + request_type + secrets.token_bytes(4)
        async with asyncio.timeout(1.5):
            await self.socket.send(request)
            frames = await self.socket.recv_multipart()
        if len(frames) != 2 or len(frames[0]) != 22 or frames[0][:6] != request:
            raise ValueError('invalid Groot2 reply')
        return frames[0][6:].hex(), frames[1]

    async def tree(self):
        return await self._read(b'T')

    async def status(self):
        return await self._read(b'S')

    def close(self):
        self.socket.close()


async def observe(ws, context, endpoint):
    delay = 0.5
    while not ws.closed:
        reader = None
        try:
            reader = GrootReader(context, endpoint)
            tree_id, payload = await reader.tree()
            trees, uids = parse_tree(payload)
            previous = None
            while not ws.closed:
                status_id, payload = await reader.status()
                if status_id != tree_id:
                    raise ValueError('publisher restarted')
                status = parse_status(payload, uids)
                if previous is None:
                    await ws.send_json({'type': 'tree', 'id': tree_id, 'trees': trees, 'states': status})
                    delay = 0.5
                elif status != previous:
                    await ws.send_json({'type': 'status', 'id': tree_id, 'states': status})
                previous = status
                await asyncio.sleep(0.1)
        except (TimeoutError, ValueError, KeyError, ElementTree.ParseError, zmq.ZMQError):
            if not ws.closed:
                await ws.send_json({'type': 'disconnected'})
        except ConnectionError:
            return
        finally:
            if reader is not None:
                reader.close()
        await asyncio.sleep(delay)
        delay = min(delay * 2, 4)


async def monitor(request):
    if request.headers.get('Origin') != f'http://127.0.0.1:{request.app[WEB_PORT]}':
        raise web.HTTPForbidden()
    ws = web.WebSocketResponse(heartbeat=5, max_msg_size=1024)
    await ws.prepare(request)
    try:
        first = await ws.receive(timeout=5)
        if first.type != WSMsgType.TEXT:
            raise ValueError('expected a target')
        endpoint = target_endpoint(first.json())
    except (TimeoutError, ValueError):
        await ws.close(code=1008, message=b'invalid target')
        return ws

    task = asyncio.create_task(observe(ws, request.app[CONTEXT], endpoint))
    try:
        async for message in ws:
            if message.type in (WSMsgType.TEXT, WSMsgType.BINARY):
                await ws.close(code=1008, message=b'one target per connection')
                break
    finally:
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
    return ws


@web.middleware
async def local_host(request, handler):
    if request.host != f'127.0.0.1:{request.app[WEB_PORT]}':
        raise web.HTTPForbidden()
    return await handler(request)


async def serve_asset(request):
    asset = request.match_info.get('asset') or 'bt_editor.html'
    if asset not in ASSETS:
        raise web.HTTPNotFound()
    return web.FileResponse(DIRECTORY / asset, headers={'X-Content-Type-Options': 'nosniff'})


async def zmq_context(app):
    app[CONTEXT] = zmq.asyncio.Context()
    yield
    app[CONTEXT].destroy(linger=0)


def create_app(port):
    app = web.Application(middlewares=[local_host])
    app[WEB_PORT] = port
    app.cleanup_ctx.append(zmq_context)
    app.router.add_get('/monitor', monitor)
    app.router.add_get('/', serve_asset)
    app.router.add_get('/{asset}', serve_asset)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Local read-only Groot2 bridge for BT Editor')
    parser.add_argument('--port', type=int, default=8790)
    args = parser.parse_args()
    if not 1024 <= args.port <= 65535:
        parser.error('--port must be between 1024 and 65535')
    web.run_app(create_app(args.port), host='127.0.0.1', port=args.port, access_log=None)
