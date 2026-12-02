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

test('backend connects to the robot and tracks mission position reports', async (t) => {
  let robot;
  let nextLine;
  let resolveConnection;
  const connection = new Promise((resolve) => {
    resolveConnection = resolve;
  });
  const robotServer = net.createServer((socket) => {
    robot = socket;
    nextLine = createLineReader(socket);
    socket.write('READY\n');
    resolveConnection();
  });
  await new Promise((resolve) => robotServer.listen(0, '127.0.0.1', resolve));

  const backend = createBackend({
    httpHost: '127.0.0.1',
    httpPort: 0,
    robotHost: '127.0.0.1',
    robotPort: robotServer.address().port,
    moveTimeoutMs: 3000,
    reconnectIntervalMs: 100,
  });
  t.after(async () => {
    await backend.close();
    await new Promise((resolve) => robotServer.close(resolve));
  });

  await backend.listen();
  await connection;
  assert.equal(await nextLine(), 'WELCOME');
  robot.write('POSITION 0 0 E\n');
  assert.equal(await nextLine(), 'POSITION_ACK 0 0');

  const baseUrl = `http://127.0.0.1:${backend.httpServer.address().port}`;
  const moveResponse = fetch(`${baseUrl}/api/robot/move`, {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify({ startNode: 0, heading: 'E', destinationNode: 9 }),
  });

  assert.equal(await nextLine(), 'MISSION 1 0 E 9');
  robot.write('POSITION 1 7 E\n');
  assert.equal(await nextLine(), 'POSITION_ACK 1 7');

  const statusResponse = await fetch(`${baseUrl}/api/robot/status`);
  assert.deepEqual(await statusResponse.json(), {
    connected: true,
    movementInProgress: true,
    node: 7,
    heading: 'E',
    requiresSynchronization: false,
  });

  robot.write('POSITION 1 9 E\n');
  assert.equal(await nextLine(), 'POSITION_ACK 1 9');
  robot.write('ARRIVED 1 9\n');
  assert.equal(await nextLine(), 'ARRIVED_ACK 1');

  const response = await moveResponse;
  assert.equal(response.status, 200);
  assert.deepEqual(await response.json(), {
    completed: true,
    startNode: 0,
    destinationNode: 9,
    node: 9,
    heading: 'E',
  });

  const rejectedMove = fetch(`${baseUrl}/api/robot/move`, {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify({ startNode: 9, heading: 'E', destinationNode: 12 }),
  });
  assert.equal(await nextLine(), 'MISSION 2 9 E 12');
  robot.write('ERREUR ITINERAIRE_IMPOSSIBLE\n');

  const rejectedResponse = await rejectedMove;
  assert.equal(rejectedResponse.status, 422);
  assert.equal((await rejectedResponse.json()).requiresSynchronization, false);
});

test('move request requires a valid starting orientation', async (t) => {
  const robotServer = net.createServer();
  await new Promise((resolve) => robotServer.listen(0, '127.0.0.1', resolve));
  const backend = createBackend({
    httpHost: '127.0.0.1',
    httpPort: 0,
    robotHost: '127.0.0.1',
    robotPort: robotServer.address().port,
  });
  await backend.listen();

  t.after(async () => {
    await backend.close();
    await new Promise((resolve) => robotServer.close(resolve));
  });

  const response = await fetch(
    `http://127.0.0.1:${backend.httpServer.address().port}/api/robot/move`,
    {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ startNode: 1, destinationNode: 3, heading: 'NORTH' }),
    },
  );

  assert.equal(response.status, 400);
});
