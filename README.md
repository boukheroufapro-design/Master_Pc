# MasterPc

This project was generated using [Angular CLI](https://github.com/angular/angular-cli) version 22.2.2.

## Development server

To start a local development server, run:

```bash
ng serve
```

Once the server is running, open your browser and navigate to `http://localhost:4200/`. The application will automatically reload whenever you modify any of the source files.

```bash
ng generate --help
```

## Building

To build the project run:

```bash
ng build
```

This will compile your project and store the build artifacts in the `dist/` directory. By default, the production build optimizes your application for performance and speed.

## Running unit tests

To execute unit tests with the [Vitest](https://vitest.dev/) test runner, use the following command:

```bash
ng test
```

## Robot backend

The backend runs two local servers:

- HTTP API: `127.0.0.1:3000`, used by the Angular app.
- Arduino TCP link: port `5050`, bound to `0.0.0.0` by default so the board can connect over Wi-Fi.

Open two terminals in the `Master_Pc` project folder, the folder containing `package.json`. If a terminal is currently in its parent folder (`Master Pc`), first run `cd .\Master_Pc`.

In the first terminal, start the backend and leave it running:

```bash
npm run backend
```

In the second terminal, start the Angular app:

```bash
npm start
```

The map is a complete 4-by-3 grid. Nodes are numbered from 1 to 12, left to right and top to bottom. The app sends the selected start node, initial orientation, and destination directly to the robot. The robot is responsible for navigating to the destination; the backend does not calculate or send a path. The top of the grid corresponds to physical east: `up` = east, `right` = south, `down` = west, and `left` = north.

The Arduino connects to the computer's LAN IP on port `5050` and uses this newline-delimited TCP protocol:

1. Send `READY` (or `READY <token>` if authentication is enabled); the backend replies `WELCOME`.
2. Receive `GO <sequence> <start> <heading> <destination>`, where `<heading>` is `up`, `right`, `down`, or `left`. Navigate to the destination autonomously.
3. After connecting, report the current location with `POSITION 0 <node> <heading>`. During a move, report each reached node with `POSITION <sequence> <node> <heading>` using the `GO` sequence. The backend updates `/api/robot/status` and replies `POSITION_ACK <sequence> <node>`. The web app polls this status and highlights the reported node.
4. On arrival, send `ARRIVED <sequence> <destination>`. The backend replies `ARRIVED_ACK <sequence>` and completes the request.
5. On a movement failure, send `FAULT <message>`. The backend marks the robot position unknown.

The backend returns success to the web app only after the arrival message. The project currently has no Arduino firmware source file, so the robot firmware must be updated to implement this protocol before the new movement flow will work.

Configuration can be supplied with environment variables:

- `API_HOST` and `API_PORT` (defaults: `127.0.0.1` and `3000`)
- `ROBOT_TCP_HOST` and `ROBOT_TCP_PORT` (defaults: `0.0.0.0` and `5050`)
- `ROBOT_STEP_TIMEOUT_MS` (maximum wait for the robot to reach its destination; default: `120000`)
- `ROBOT_TOKEN` (optional; if set, the Arduino must send `READY <token>`)

If a robot disconnects or misses an acknowledgement, the backend marks its position as unknown. After manually checking the robot's actual node and heading, synchronize the backend with:

```http
POST /api/robot/synchronize
Content-Type: application/json

{"node": 1, "heading": "up"}
```

Run backend tests with:

```bash
npm run test:backend
```

## Running end-to-end tests

For end-to-end (e2e) testing, run:

```bash
ng e2e
```

Angular CLI does not come with an end-to-end testing framework by default. You can choose one that suits your needs.

## Additional Resources

For more information on using the Angular CLI, including detailed command references, visit the [Angular CLI Overview and Command Reference](https://angular.dev/tools/cli) page.
