import { createServer as createHttpServer } from 'node:http';
import { createConnection as createTcpConnection } from 'node:net';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const MAX_BODY_BYTES = 16 * 1024;
const MAX_LINE_LENGTH = 1024;
const HEADINGS = ['N', 'E', 'S', 'O'];

class HttpError extends Error {
  constructor(status, message) {
    super(message);
    this.status = status;
  }
}

class RobotMissionError extends Error {}

function sendJson(response, status, value) {
  if (response.destroyed || response.writableEnded) {
    return;
  }

  const body = JSON.stringify(value);
  response.writeHead(status, {
    'content-type': 'application/json; charset=utf-8',
    'content-length': Buffer.byteLength(body),
  });
  response.end(body);
}

async function readJson(request) {
  let body = '';

  for await (const chunk of request) {
    body += chunk;
    if (Buffer.byteLength(body) > MAX_BODY_BYTES) {
      throw new HttpError(413, 'Request body is too large.');
    }
  }

  try {
    return JSON.parse(body);
  } catch {
    throw new HttpError(400, 'Request body must be valid JSON.');
  }
}

function validNode(node) {
  return Number.isInteger(node) && node >= 0 && node <= 12;
}

function validDestination(node) {
  return Number.isInteger(node) && node >= 1 && node <= 12;
}

function listen(server, port, host) {
  return new Promise((resolve, reject) => {
    const onError = (error) => {
      server.off('listening', onListening);
      reject(error);
    };
    const onListening = () => {
      server.off('error', onError);
      resolve(server.address());
    };

    server.once('error', onError);
    server.once('listening', onListening);
    server.listen(port, host);
  });
}

function closeServer(server) {
  return new Promise((resolve, reject) => {
    if (!server.listening) {
      resolve();
      return;
    }

    server.close((error) => {
      if (error) reject(error);
      else resolve();
    });
  });
}

export function createBackend(options = {}) {
  const httpHost = options.httpHost ?? process.env.API_HOST ?? '127.0.0.1';
  const httpPort = options.httpPort ?? Number(process.env.API_PORT ?? 3000);
  const robotHost = options.robotHost ?? process.env.ROBOT_TCP_HOST ?? '192.168.4.1';
  const robotPort = options.robotPort ?? Number(process.env.ROBOT_TCP_PORT ?? 5000);
  const moveTimeoutMs =
    options.moveTimeoutMs ??
    Number(process.env.ROBOT_MOVE_TIMEOUT_MS ?? process.env.ROBOT_STEP_TIMEOUT_MS ?? 120000);
  const reconnectIntervalMs = options.reconnectIntervalMs ?? 2000;

  if (!Number.isInteger(moveTimeoutMs) || moveTimeoutMs < 1) {
    throw new Error('ROBOT_MOVE_TIMEOUT_MS must be a positive integer.');
  }
  if (!Number.isInteger(reconnectIntervalMs) || reconnectIntervalMs < 1) {
    throw new Error('reconnectIntervalMs must be a positive integer.');
  }

  let robot = null;
  let reconnectTimer = null;
  let isClosing = false;
  let pendingMove = null;
  let movementInProgress = false;
  let currentNode = null;
  let currentHeading = null;
  let nextSequence = 1;

  function rejectPendingMove(error, socket) {
    if (!pendingMove || (socket && pendingMove.connection.socket !== socket)) {
      return;
    }

    const pending = pendingMove;
    pendingMove = null;
    clearTimeout(pending.timer);
    pending.reject(error);
  }

  function resolvePendingMove(connection, sequence, node) {
    const pending = pendingMove;
    if (
      !pending ||
      pending.connection !== connection ||
      pending.sequence !== sequence ||
      pending.destinationNode !== node
    ) {
      return false;
    }

    pendingMove = null;
    clearTimeout(pending.timer);
    connection.socket.write(`ARRIVED_ACK ${sequence}\n`);
    pending.resolve();
    return true;
  }

  function handleRobotLine(line, connection) {
    if (line === 'READY') {
      connection.ready = true;
      clearTimeout(connection.handshakeTimer);
      connection.socket.write('WELCOME\n');
      console.log(`Robot connected from ${connection.socket.remoteAddress}.`);
      return;
    }

    if (line.startsWith('FAULT ')) {
      rejectPendingMove(new Error(line.slice('FAULT '.length)), connection.socket);
      return;
    }
    if (line.startsWith('ERREUR ')) {
      rejectPendingMove(new RobotMissionError(line), connection.socket);
      return;
    }

    const positionMatch = /^POSITION (\d+) (\d+) ([NESO])$/.exec(line);
    if (positionMatch) {
      const [, sequenceText, nodeText, heading] = positionMatch;
      const sequence = Number(sequenceText);
      const node = Number(nodeText);

      if (!validNode(node)) {
        rejectPendingMove(new Error(`Robot reported invalid node ${nodeText}.`), connection.socket);
        return;
      }
      const reportsActiveMove =
        pendingMove?.connection === connection && pendingMove.sequence === sequence;
      const reportsIdlePosition = !pendingMove && sequence === 0;
      if (reportsActiveMove || reportsIdlePosition) {
        currentNode = node;
        currentHeading = heading;
        connection.socket.write(`POSITION_ACK ${sequence} ${node}\n`);
      }
      return;
    }

    const arrivalMatch = /^ARRIVED (\d+) (\d+)$/.exec(line);
    if (arrivalMatch) {
      const sequence = Number(arrivalMatch[1]);
      const node = Number(arrivalMatch[2]);

      if (!validDestination(node)) {
        rejectPendingMove(new Error(`Robot reported invalid arrival node ${arrivalMatch[2]}.`), connection.socket);
        return;
      }
      if (pendingMove?.connection === connection && pendingMove.sequence === sequence) {
        if (pendingMove.destinationNode !== node) {
          rejectPendingMove(
            new Error(`Robot reported arrival at node ${node}, expected ${pendingMove.destinationNode}.`),
            connection.socket,
          );
          return;
        }

        currentNode = node;
        resolvePendingMove(connection, sequence, node);
      }
    }
  }

  function scheduleRobotReconnect() {
    if (isClosing || reconnectTimer) {
      return;
    }

    reconnectTimer = setTimeout(() => {
      reconnectTimer = null;
      connectToRobot();
    }, reconnectIntervalMs);
    reconnectTimer.unref();
  }

  function connectToRobot() {
    if (isClosing || robot) {
      return;
    }

    const socket = createTcpConnection({ host: robotHost, port: robotPort });
    socket.setEncoding('utf8');
    socket.setNoDelay(true);

    const connection = {
      socket,
      ready: false,
      buffer: '',
      handshakeTimer: setTimeout(() => {
        if (!connection.ready) {
          socket.destroy(new Error('Robot handshake timed out.'));
        }
      }, 10000),
    };
    robot = connection;

    socket.on('connect', () => {
      console.log(`Connecting to robot at ${robotHost}:${robotPort}.`);
    });

    socket.on('data', (chunk) => {
      connection.buffer += chunk;
      if (connection.buffer.length > MAX_LINE_LENGTH && !connection.buffer.includes('\n')) {
        socket.destroy(new Error('Robot message is too long.'));
        return;
      }

      let newlineIndex = connection.buffer.indexOf('\n');
      while (newlineIndex !== -1) {
        const line = connection.buffer.slice(0, newlineIndex).trim();
        connection.buffer = connection.buffer.slice(newlineIndex + 1);
        if (line) {
          handleRobotLine(line, connection);
        }
        newlineIndex = connection.buffer.indexOf('\n');
      }
    });

    socket.on('error', (error) => {
      console.error(`Robot connection error: ${error.message}`);
      rejectPendingMove(error, socket);
    });

    socket.on('close', () => {
      clearTimeout(connection.handshakeTimer);
      if (robot === connection) {
        robot = null;
        currentNode = null;
        currentHeading = null;
      }
      rejectPendingMove(new Error('Robot disconnected before reaching the destination.'), socket);
      if (!isClosing) {
        console.log('Robot disconnected. Retrying connection.');
        scheduleRobotReconnect();
      }
    });
  }

  async function handleMove(request, response) {
    const body = await readJson(request);
    const { startNode, destinationNode, heading } = body ?? {};

    if (
      !validNode(startNode) ||
      !validDestination(destinationNode) ||
      startNode === destinationNode ||
      !HEADINGS.includes(heading)
    ) {
      throw new HttpError(
        400,
        'startNode must be from 0 to 12, destinationNode from 1 to 12, and heading must be N, E, S, or O.',
      );
    }
    if (movementInProgress) {
      throw new HttpError(409, 'Another robot movement is already in progress.');
    }
    if (!robot?.ready || robot.socket.destroyed) {
      throw new HttpError(503, 'No ready Arduino is connected over TCP.');
    }
    if (currentNode !== null && currentNode !== startNode) {
      throw new HttpError(
        409,
        `Robot position is node ${currentNode}, not node ${startNode}. Synchronize the robot position first.`,
      );
    }

    const connection = robot;
    movementInProgress = true;
    currentNode = startNode;
    currentHeading = heading;
    const sequence = nextSequence;
    nextSequence = nextSequence === 2147483647 ? 1 : nextSequence + 1;

    try {
      await sendMoveAndWait(connection, sequence, startNode, heading, destinationNode);

      sendJson(response, 200, {
        completed: true,
        startNode,
        destinationNode,
        node: currentNode,
        heading: currentHeading,
      });
    } catch (error) {
      const missionRejected = error instanceof RobotMissionError;
      if (!missionRejected) {
        currentNode = null;
        currentHeading = null;
      }
      console.error(`Robot movement failed: ${error.message}`);
      sendJson(response, missionRejected ? 422 : 502, {
        error: missionRejected ? 'Robot rejected the mission.' : 'Robot failed to reach the destination.',
        details: error.message,
        requiresSynchronization: !missionRejected,
      });
    } finally {
      movementInProgress = false;
    }
  }

  function sendMoveAndWait(connection, sequence, startNode, heading, destinationNode) {
    return new Promise((resolve, reject) => {
      if (!connection.ready || connection.socket.destroyed) {
        reject(new Error('Robot is not connected.'));
        return;
      }
      if (pendingMove) {
        reject(new Error('Another robot move is awaiting completion.'));
        return;
      }

      const pending = {
        connection,
        sequence,
        destinationNode,
        resolve,
        reject,
        timer: null,
      };
      pending.timer = setTimeout(() => {
        if (pendingMove === pending) {
          pendingMove = null;
          reject(new Error(`Timed out waiting for the robot to reach node ${destinationNode}.`));
        }
      }, moveTimeoutMs);
      pendingMove = pending;

      connection.socket.write(`MISSION ${sequence} ${startNode} ${heading} ${destinationNode}\n`, (error) => {
        if (error) {
          rejectPendingMove(error, connection.socket);
        }
      });
    });
  }

  async function handleSynchronize(request, response) {
    const body = await readJson(request);
    const { node, heading } = body ?? {};

    if (!validNode(node) || !HEADINGS.includes(heading)) {
      throw new HttpError(
        400,
        'node must be from 0 to 12 and heading must be N, E, S, or O.',
      );
    }
    if (movementInProgress) {
      throw new HttpError(409, 'Cannot synchronize while the robot is moving.');
    }

    currentNode = node;
    currentHeading = heading;
    sendJson(response, 200, { synchronized: true, node, heading });
  }

  const httpServer = createHttpServer(async (request, response) => {
    const url = new URL(request.url, 'http://localhost');

    try {
      if (request.method === 'GET' && url.pathname === '/api/health') {
        sendJson(response, 200, { status: 'ok' });
        return;
      }

      if (request.method === 'GET' && url.pathname === '/api/robot/status') {
        sendJson(response, 200, {
          connected: Boolean(robot?.ready && !robot.socket.destroyed),
          movementInProgress,
          node: currentNode,
          heading: currentHeading,
          requiresSynchronization: currentHeading === null,
        });
        return;
      }

      if (request.method === 'POST' && url.pathname === '/api/robot/move') {
        await handleMove(request, response);
        return;
      }

      if (request.method === 'POST' && url.pathname === '/api/robot/synchronize') {
        await handleSynchronize(request, response);
        return;
      }

      sendJson(response, 404, { error: 'Route not found.' });
    } catch (error) {
      if (error instanceof HttpError) {
        sendJson(response, error.status, { error: error.message });
        return;
      }

      console.error(`HTTP request failed: ${error.message}`);
      sendJson(response, 500, { error: 'Internal backend error.' });
    }
  });

  return {
    httpServer,
    listen() {
      return listen(httpServer, httpPort, httpHost).then((address) => {
        connectToRobot();
        return address;
      });
    },
    close() {
      isClosing = true;
      clearTimeout(reconnectTimer);
      if (robot) {
        robot.socket.destroy();
      }
      rejectPendingMove(new Error('Backend is shutting down.'));
      return closeServer(httpServer);
    },
  };
}

const isDirectRun =
  process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);

if (isDirectRun) {
  const backend = createBackend();
  backend
    .listen()
    .then(() => {
      console.log(`HTTP API listening on http://127.0.0.1:${process.env.API_PORT ?? 3000}.`);
      console.log(
        `Connecting to Arduino TCP server at ${process.env.ROBOT_TCP_HOST ?? '192.168.4.1'}:${process.env.ROBOT_TCP_PORT ?? 5000}.`,
      );
    })
    .catch((error) => {
      console.error(`Backend failed to start: ${error.message}`);
      process.exitCode = 1;
    });
}
