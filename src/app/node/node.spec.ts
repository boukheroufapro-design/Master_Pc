import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { Node } from './node';

describe('Node', () => {
  let component: Node;
  let fixture: ComponentFixture<Node>;
  let httpTestingController: HttpTestingController;

  beforeEach(async () => {
    await TestBed.configureTestingModule({
      imports: [Node],
      providers: [provideHttpClient(), provideHttpClientTesting()],
    }).compileComponents();

    fixture = TestBed.createComponent(Node);
    component = fixture.componentInstance;
    httpTestingController = TestBed.inject(HttpTestingController);
    fixture.detectChanges();

    httpTestingController.expectOne('/api/robot/status').flush({
      connected: true,
      movementInProgress: false,
      node: null,
      heading: null,
      requiresSynchronization: false,
    });
  });

  afterEach(() => {
    httpTestingController.verify();
  });

  it('sends the selected start, heading, and destination to the robot', () => {
    expect(fixture.nativeElement.querySelectorAll('.node')).toHaveLength(13);
    (fixture.nativeElement.querySelector('[data-node="0"]') as HTMLButtonElement).click();
    (fixture.nativeElement.querySelector('[data-node="9"]') as HTMLButtonElement).click();
    component.selectHeading('E');
    component.sendToRobot();

    const request = httpTestingController.expectOne('/api/robot/move');
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({
      startNode: 0,
      heading: 'E',
      destinationNode: 9,
    });

    request.flush({ completed: true, node: 9, heading: 'E' });
    expect(component.robotNode).toBe(9);
    expect(component.statusMessage).toContain('arrivé au nœud 9');
  });

  it('highlights the node reported as the robot current position', () => {
    component.robotNode = 7;
    fixture.detectChanges();

    const robotNode = fixture.nativeElement.querySelector('[data-node="7"]') as HTMLButtonElement;
    expect(robotNode.classList.contains('node-robot')).toBe(true);
    expect(robotNode.getAttribute('aria-label')).toContain('position actuelle du robot');
  });

  it('keeps the selected nodes and reports a movement error', () => {
    (fixture.nativeElement.querySelector('[data-node="4"]') as HTMLButtonElement).click();
    (fixture.nativeElement.querySelector('[data-node="8"]') as HTMLButtonElement).click();
    component.sendToRobot();

    const request = httpTestingController.expectOne('/api/robot/move');
    request.flush(null, { status: 503, statusText: 'Service Unavailable' });

    expect(component.startNode).toBe(4);
    expect(component.destinationNode).toBe(8);
    expect(component.isSending).toBe(false);
    expect(component.errorMessage).toContain('503');
  });
});
