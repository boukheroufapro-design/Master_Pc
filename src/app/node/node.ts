import { HttpClient, HttpErrorResponse } from '@angular/common/http';
import { ChangeDetectorRef, Component, DestroyRef, inject, NgZone, OnInit } from '@angular/core';
import { takeUntilDestroyed } from '@angular/core/rxjs-interop';
import { interval } from 'rxjs';

type Heading = 'up' | 'right' | 'down' | 'left';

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
  readonly nodes = Array.from({ length: 12 }, (_, index) => index + 1);
  readonly headings: Heading[] = ['up', 'right', 'down', 'left'];
  readonly statusEndpoint = '/api/robot/status';
  readonly moveEndpoint = '/api/robot/move';

  startNode: number | null = null;
  destinationNode: number | null = null;
  heading: Heading = 'up';
  robotNode: number | null = null;
  robotHeading: Heading | null = null;
  robotConnected = false;
  isSending = false;
  statusMessage = 'Sélectionnez le nœud de départ sur la carte.';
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

    this.destinationNode = node;
    this.statusMessage = `Arrivée sélectionnée : nœud ${node}. Prêt à envoyer les consignes au robot.`;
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
    this.statusMessage = 'Consignes envoyées. En attente de l’arrivée du robot…';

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
          this.moveRequestPending = false;
          this.isSending = false;
          this.errorMessage = `${reason}. Vérifiez la connexion du robot et sa position, puis réessayez.`;
          this.statusMessage = 'Le déplacement du robot a échoué.';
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
    this.statusMessage = 'Sélectionnez le nœud de départ sur la carte.';
  }

  headingLabel(heading: Heading): string {
    const labels: Record<Heading, string> = {
      up: 'Est',
      right: 'Sud',
      down: 'Ouest',
      left: 'Nord',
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
