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

The backend exposes an HTTP API and connects to the robot over TCP:

- HTTP API: `127.0.0.1:3000`, used by the Angular app.
- Robot TCP: `192.168.4.1:5000`, reached while the PC is connected to the robot's Wi-Fi access point.

Open two terminals in the `Master_Pc` project folder, the folder containing `package.json`. If a terminal is currently in its parent folder (`Master Pc`), first run `cd .\Master_Pc`.

In the first terminal, start the backend and leave it running:

```bash
npm run backend
```

In the second terminal, start the Angular app:

```bash
npm start
```

The map displays the actual 13-node circuit used by `Pathfinding.cpp` (nodes 0–12). The app sends a start node, initial heading (`N`, `E`, `S`, `O`) and destination to the robot. Node 0 is the special starting point between nodes 5 and 7; it cannot be a destination. The Arduino calculates the route locally with `Pathfinding.cpp` and `Pathfinding.h`; the PC does not calculate a path.

The sketch creates its own Wi-Fi access point and TCP server at `192.168.4.1:5000`. Connect the PC to the robot's Wi-Fi network before starting `npm run backend`. The backend connects to the robot and uses this newline-delimited protocol:

1. The robot sends `READY`; the backend replies `WELCOME`.
2. The backend sends `MISSION <sequence> <start> <heading> <destination>`. The robot replies `OK <route>` or `ERREUR <reason>`, then follows its locally calculated route.
3. At each reached node, the robot sends `POSITION <sequence> <node> <heading>`. The backend updates `/api/robot/status` and replies `POSITION_ACK <sequence> <node>`. The web app polls this status and highlights the reported node.
4. On arrival, the robot sends `ARRIVED <sequence> <destination>`. The backend replies `ARRIVED_ACK <sequence>` and completes the request.
5. On a safety stop, the robot sends `FAULT <sequence> <node> <reason>`; the backend marks its position unknown.

Keep `suiveur_ligneV5_wifi.ino`, `Pathfinding.cpp`, and `Pathfinding.h` together in the Arduino sketch folder when compiling. The sketch retains its serial `MISSION <start> <heading> <destination>` command for USB use; the backend uses the sequenced form over Wi-Fi.

Configuration can be supplied with environment variables:

- `API_HOST` and `API_PORT` (defaults: `127.0.0.1` and `3000`)
- `ROBOT_TCP_HOST` and `ROBOT_TCP_PORT` (defaults: `192.168.4.1` and `5000`)
- `ROBOT_MOVE_TIMEOUT_MS` (maximum wait for the robot to reach its destination; default: `120000`)

If the robot disconnects or misses an acknowledgement, the backend marks its position as unknown and retries its TCP connection. After manually checking the robot's actual node and heading, synchronize the backend with:

```http
POST /api/robot/synchronize
Content-Type: application/json

{"node": 0, "heading": "E"}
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
