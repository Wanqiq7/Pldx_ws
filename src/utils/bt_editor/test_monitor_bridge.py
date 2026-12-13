import asyncio
import socket
import struct
import unittest

import zmq.asyncio
from aiohttp import ClientSession, WSServerHandshakeError, web

from monitor_bridge import create_app, parse_status, parse_tree, target_endpoint


TREE = b'''<root BTCPP_format="4">
    <BehaviorTree ID="Main" _fullpath=""><Sequence name="Root" _uid="1">
        <SubTree ID="Shared" _fullpath="Shared" _uid="2"/>
        <SubTree ID="Shared" _fullpath="Named" _uid="3"/>
    </Sequence></BehaviorTree>
    <BehaviorTree ID="Shared" _fullpath="Shared::2"><AlwaysSuccess name="Same" _uid="4"/></BehaviorTree>
    <BehaviorTree ID="Shared" _fullpath="Named"><AlwaysSuccess name="Same" _uid="5"/></BehaviorTree>
    <TreeNodesModel><Action ID="AlwaysSuccess"/></TreeNodesModel>
</root>'''
STATUS = b''.join(struct.pack('<HB', uid, code) for uid, code in enumerate([0, 1, 12, 13, 4], 1))


class MonitorProtocolTest(unittest.TestCase):
    def test_tree_instances_and_status_uids(self):
        trees, uids = parse_tree(TREE)
        self.assertEqual([1, 2], [node['tree'] for node in trees[0]['nodes'][1:]])
        self.assertEqual(trees[1]['nodes'][0]['name'], trees[2]['nodes'][0]['name'])
        self.assertEqual(parse_status(STATUS, uids), {1: 0, 2: 1, 3: 12, 4: 13, 5: 4})
        with self.assertRaises(ValueError):
            parse_status(STATUS[:-3] + STATUS[:3], uids)
        with self.assertRaises(ValueError):
            parse_tree(TREE.replace(b'<root', b'<!DOCTYPE root><root'))

    def test_endpoints(self):
        self.assertEqual(target_endpoint({'host': 'robot.local', 'port': 1667}), 'tcp://robot.local:1667')
        self.assertEqual(target_endpoint({'host': '::1', 'port': 1667}), 'tcp://[::1]:1667')
        for host in ('', 'tcp://robot', 'robot/path', '1.2.3.4:123', 'fe80::1%router'):
            with self.subTest(host=host), self.assertRaises(ValueError):
                target_endpoint({'host': host, 'port': 1667})


class MonitorSocketTest(unittest.IsolatedAsyncioTestCase):
    async def test_read_only_reconnect_and_uuid(self):
        context = zmq.asyncio.Context()
        self.addCleanup(context.destroy, linger=0)
        publisher = context.socket(zmq.REP)
        endpoint = publisher.bind_to_random_port('tcp://127.0.0.1')
        with socket.socket() as listener:
            listener.bind(('127.0.0.1', 0))
            listener.listen()
            port = listener.getsockname()[1]
            runner = web.AppRunner(create_app(port))
            await runner.setup()
            await web.SockSite(runner, listener).start()
            origin = f'http://127.0.0.1:{port}'
            requests = []

            async def simulate_publisher():
                while True:
                    frames = await publisher.recv_multipart()
                    self.assertEqual(len(frames), 1)
                    request = frames[0]
                    self.assertEqual((len(request), request[0]), (6, 2))
                    kind = request[1:2]
                    requests.append(kind)
                    self.assertIn(kind, (b'T', b'S'))
                    uuid = b'A' if len(requests) < 4 else b'B'
                    await publisher.send_multipart([request + uuid * 16, TREE if kind == b'T' else STATUS])

            simulation = asyncio.create_task(simulate_publisher())
            try:
                async with ClientSession() as client:
                    async with client.get(f'{origin}/monitor_bridge.py') as response:
                        self.assertEqual(response.status, 404)
                    with self.assertRaises(WSServerHandshakeError) as denied:
                        await client.ws_connect(f'{origin}/monitor', origin='http://other.example')
                    self.assertEqual(denied.exception.status, 403)
                    async with client.ws_connect(f'{origin}/monitor', origin=origin) as ws:
                        await ws.send_json({'host': '127.0.0.1', 'port': endpoint})
                        tree = await ws.receive_json(timeout=3)
                        self.assertEqual(tree['id'], '41' * 16)
                        self.assertEqual(await ws.receive_json(timeout=3), {'type': 'disconnected'})
                        tree = await ws.receive_json(timeout=3)
                        self.assertEqual(tree['id'], '42' * 16)
                        self.assertEqual(requests[:6], [b'T', b'S', b'S', b'S', b'T', b'S'])
                        await ws.send_json({'type': 'set_blackboard'})
                        await ws.receive(timeout=3)
                        self.assertEqual(ws.close_code, 1008)
            finally:
                simulation.cancel()
                await asyncio.gather(simulation, return_exceptions=True)
                await runner.cleanup()


if __name__ == '__main__':
    unittest.main()
