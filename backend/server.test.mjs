import assert from 'node:assert/strict';
import net from 'node:net';
import test from 'node:test';
import { createBackend } from './server.mjs';

function createLineReader(socket) {
  let buffer = '';
  const lines = [];
  const waiters = [];

  socket.setEncoding('utf8');
  socket.on('data', (chunk) => {
    buffer += chunk;

    let newlineIndex = buffer.indexOf('\n');
    while (newlineIndex !== -1) {
      const line = buffer.slice(0, newlineIndex).trim();
      buffer = buffer.slice(newlineIndex + 1);
      const waiter = waiters.shift();
      if (waiter) waiter(line);
      else lines.push(line);
      newlineIndex = buffer.indexOf('\n');
    }
  });

  return () =>
    new Promise((resolve) => {
      const line = lines.shift();
      if (line !== undefined) resolve(line);
      else waiters.push(resolve);
    });
}

test('pathfinding endpoint is no longer available', async (t) => {
  const backend = createBackend({
    httpHost: '127.0.0.1',
    httpPort: 0,
    robotHost: '127.0.0.1',
    robotPort: 0,
  });
  await backend.listen();

  t.after(() => backend.close());

  const response = await fetch(`http://127.0.0.1:${backend.httpServer.address().port}/api/robot/path`, {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify({ startNode: 1, destinationNode: 12 }),
  });

  assert.equal(response.status, 404);
});

test('backend sends the destination and tracks position reports from the Arduino', async (t) => {
  const backend = createBackend({
    httpHost: '127.0.0.1',
    httpPort: 0,
    robotHost: '127.0.0.1',
    robotPort: 0,
    ackTimeoutMs: 3000,
  });
  const [, robotAddress] = await backend.listen();
  const robot = net.createConnection(robotAddress.port, '127.0.0.1');
  const nextLine = createLineReader(robot);

  t.after(async () => {
    robot.destroy();
    await backend.close();
  });

  await new Promise((resolve, reject) => {
    robot.once('connect', resolve);
    robot.once('error', reject);
  });
  robot.write('READY\n');
  assert.equal(await nextLine(), 'WELCOME');
  robot.write('POSITION 0 1 up\n');
  assert.equal(await nextLine(), 'POSITION_ACK 0 1');

  const baseUrl = `http://127.0.0.1:${backend.httpServer.address().port}`;
  const moveResponse = fetch(`${baseUrl}/api/robot/move`, {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify({ startNode: 1, heading: 'up', destinationNode: 3 }),
  });

  assert.equal(await nextLine(), 'GO 1 1 up 3');
  robot.write('POSITION 1 2 right\n');
  assert.equal(await nextLine(), 'POSITION_ACK 1 2');

  const statusResponse = await fetch(`${baseUrl}/api/robot/status`);
  assert.deepEqual(await statusResponse.json(), {
    connected: true,
    movementInProgress: true,
    node: 2,
    heading: 'right',
    requiresSynchronization: false,
  });

  robot.write('POSITION 1 3 right\n');
  assert.equal(await nextLine(), 'POSITION_ACK 1 3');
  robot.write('ARRIVED 1 3\n');
  assert.equal(await nextLine(), 'ARRIVED_ACK 1');

  const response = await moveResponse;
  assert.equal(response.status, 200);
  assert.deepEqual(await response.json(), {
    completed: true,
    startNode: 1,
    destinationNode: 3,
    node: 3,
    heading: 'right',
  });
});

test('move request requires a valid starting orientation', async (t) => {
  const backend = createBackend({
    httpHost: '127.0.0.1',
    httpPort: 0,
    robotHost: '127.0.0.1',
    robotPort: 0,
  });
  await backend.listen();

  t.after(() => backend.close());

  const response = await fetch(
    `http://127.0.0.1:${backend.httpServer.address().port}/api/robot/move`,
    {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ startNode: 1, destinationNode: 3, heading: 'north' }),
    },
  );

  assert.equal(response.status, 400);
});
