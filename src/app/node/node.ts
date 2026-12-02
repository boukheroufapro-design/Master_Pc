import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { ChangeDetectorRef, Component, DestroyRef, inject, NgZone, OnInit } from '@angular/core';
import { takeUntilDestroyed } from '@angular/core/rxjs-interop';
import { interval } from 'rxjs';

type Heading = 'N' | 'E' | 'S' | 'O';

interface MapNode {
  id: number;
  x: number;
  y: number;
}

interface MapEdge {
  x1: number;
  y1: number;
  x2: number;
  y2: number;
}

interface RobotStatus {
  connected: boolean;
  movementInProgress: boolean;
  node: number | null;
  heading: Heading | null;
}

interface MoveResult {
  completed: boolean;
  node: number;
  heading: Heading;
}

@Component({
  selector: 'app-node',
  standalone: true,
  templateUrl: './node.html',
  styleUrl: './node.css',
})
export class Node implements OnInit {
  readonly nodes: MapNode[] = [
    { id: 2, x: 10, y: 16.67 },
    { id: 1, x: 32.86, y: 16.67 },
    { id: 12, x: 67.14, y: 16.67 },
    { id: 11, x: 90, y: 16.67 },
    { id: 3, x: 10, y: 50 },
    { id: 6, x: 32.86, y: 50 },
    { id: 8, x: 67.14, y: 50 },
    { id: 10, x: 90, y: 50 },
    { id: 4, x: 10, y: 83.33 },
    { id: 5, x: 32.86, y: 83.33 },
    { id: 0, x: 50, y: 83.33 },
    { id: 7, x: 67.14, y: 83.33 },
    { id: 9, x: 90, y: 83.33 },
  ];
  readonly edges: MapEdge[] = [
    { x1: 10, y1: 16.67, x2: 32.86, y2: 16.67 },
    { x1: 32.86, y1: 16.67, x2: 67.14, y2: 16.67 },
    { x1: 67.14, y1: 16.67, x2: 90, y2: 16.67 },
    { x1: 10, y1: 50, x2: 32.86, y2: 50 },
    { x1: 32.86, y1: 50, x2: 67.14, y2: 50 },
    { x1: 67.14, y1: 50, x2: 90, y2: 50 },
    { x1: 10, y1: 83.33, x2: 32.86, y2: 83.33 },
    { x1: 32.86, y1: 83.33, x2: 67.14, y2: 83.33 },
    { x1: 67.14, y1: 83.33, x2: 90, y2: 83.33 },
    { x1: 10, y1: 16.67, x2: 10, y2: 50 },
    { x1: 10, y1: 50, x2: 10, y2: 83.33 },
    { x1: 32.86, y1: 16.67, x2: 32.86, y2: 50 },
    { x1: 32.86, y1: 50, x2: 32.86, y2: 83.33 },
    { x1: 67.14, y1: 16.67, x2: 67.14, y2: 50 },
    { x1: 67.14, y1: 50, x2: 67.14, y2: 83.33 },
    { x1: 90, y1: 16.67, x2: 90, y2: 50 },
    { x1: 90, y1: 50, x2: 90, y2: 83.33 },
  ];
  readonly headings: Heading[] = ['N', 'E', 'S', 'O'];
  readonly statusEndpoint = '/api/robot/status';
  readonly moveEndpoint = '/api/robot/move';

  startNode: number | null = null;
  destinationNode: number | null = null;
  heading: Heading = 'N';
  robotNode: number | null = null;
  robotHeading: Heading | null = null;
  robotConnected = false;
  isSending = false;
  statusMessage = 'Sélectionnez le nœud de départ sur le circuit.';
  errorMessage: string | null = null;
  connectionError: string | null = null;

  private readonly http = inject(HttpClient);
  private readonly changeDetector = inject(ChangeDetectorRef);
  private readonly destroyRef = inject(DestroyRef);
  private readonly ngZone = inject(NgZone);
  private moveRequestPending = false;

  ngOnInit(): void {
    this.refreshStatus();
    this.ngZone.runOutsideAngular(() => {
      interval(1000)
        .pipe(takeUntilDestroyed(this.destroyRef))
        .subscribe(() => this.refreshStatus());
    });
  }

  selectNode(node: number): void {
    if (this.isSending) {
      return;
    }

    this.errorMessage = null;

    if (this.startNode === null) {
      this.startNode = node;
      this.destinationNode = null;
      this.statusMessage = `Départ sélectionné : nœud ${node}. Choisissez l’orientation et l’arrivée.`;
      return;
    }

    if (node === 0 || node === this.startNode) {
      this.errorMessage =
        node === 0 ? 'Le nœud 0 est réservé au départ.' : 'Le départ et l’arrivée doivent être différents.';
      return;
    }

    this.destinationNode = node;
    this.statusMessage = `Arrivée sélectionnée : nœud ${node}. Prêt à envoyer la mission.`;
  }

  selectHeading(heading: Heading): void {
    this.heading = heading;
    this.errorMessage = null;
  }

  sendToRobot(): void {
    if (this.startNode === null || this.destinationNode === null || this.isSending) {
      return;
    }

    this.errorMessage = null;
    this.isSending = true;
    this.moveRequestPending = true;
    this.statusMessage = 'Mission envoyée. En attente de l’arrivée du robot…';

    this.http
      .post<MoveResult>(this.moveEndpoint, {
        startNode: this.startNode,
        heading: this.heading,
        destinationNode: this.destinationNode,
      })
      .subscribe({
        next: (result) => {
          this.robotNode = result.node;
          this.robotHeading = result.heading;
          this.moveRequestPending = false;
          this.isSending = false;
          this.statusMessage = `Le robot est arrivé au nœud ${result.node}.`;
          this.changeDetector.markForCheck();
        },
        error: (error: HttpErrorResponse) => {
          const reason =
            error.status === 0 ? 'Backend injoignable' : `Erreur HTTP ${error.status}`;
          const details =
            typeof error.error?.details === 'string' ? ` ${error.error.details}` : '';
          this.moveRequestPending = false;
          this.isSending = false;
          this.errorMessage = `${reason}.${details} Vérifiez la connexion du robot et sa position, puis réessayez.`;
          this.statusMessage = 'La mission a échoué.';
          this.changeDetector.markForCheck();
        },
      });
  }

  resetRoute(): void {
    if (this.isSending) {
      return;
    }

    this.startNode = null;
    this.destinationNode = null;
    this.errorMessage = null;
    this.statusMessage = 'Sélectionnez le nœud de départ sur le circuit.';
  }

  headingLabel(heading: Heading): string {
    const labels: Record<Heading, string> = {
      N: 'Nord',
      E: 'Est',
      S: 'Sud',
      O: 'Ouest',
    };

    return labels[heading];
  }

  private refreshStatus(): void {
    this.http.get<RobotStatus>(this.statusEndpoint).subscribe({
      next: (status) => {
        this.ngZone.run(() => {
          this.robotConnected = status.connected;
          this.robotNode = status.node;
          this.robotHeading = status.heading;
          this.isSending = status.movementInProgress || this.moveRequestPending;
          this.connectionError = null;
          this.changeDetector.markForCheck();
        });
      },
      error: (error: HttpErrorResponse) => {
        this.ngZone.run(() => {
          this.robotConnected = false;
          this.connectionError =
            error.status === 0
              ? 'Backend injoignable.'
              : `État du robot indisponible (HTTP ${error.status}).`;
          this.changeDetector.markForCheck();
        });
      },
    });
  }
}
