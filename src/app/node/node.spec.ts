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

  it('sends the selected start, heading, and destination directly to the robot', () => {
    fixture.nativeElement.querySelectorAll('.node')[0].click();
    fixture.nativeElement.querySelectorAll('.node')[11].click();
    component.selectHeading('left');
    component.sendToRobot();

    const request = httpTestingController.expectOne('/api/robot/move');
    expect(request.request.method).toBe('POST');
    expect(request.request.body).toEqual({
      startNode: 1,
      heading: 'left',
      destinationNode: 12,
    });
    expect(httpTestingController.match('/api/robot/path')).toHaveLength(0);

    request.flush({ completed: true, node: 12, heading: 'right' });
    expect(component.robotNode).toBe(12);
    expect(component.statusMessage).toContain('arrivé au nœud 12');
  });

  it('highlights the node reported as the robot current position', () => {
    component.robotNode = 7;
    fixture.detectChanges();

    const robotNode = fixture.nativeElement.querySelectorAll('.node')[6] as HTMLButtonElement;
    expect(robotNode.classList.contains('node-robot')).toBe(true);
    expect(robotNode.getAttribute('aria-label')).toContain('position actuelle du robot');
  });

  it('keeps the selected nodes and reports a movement error', () => {
    fixture.nativeElement.querySelectorAll('.node')[3].click();
    fixture.nativeElement.querySelectorAll('.node')[7].click();
    component.sendToRobot();

    const request = httpTestingController.expectOne('/api/robot/move');
    request.flush(null, { status: 503, statusText: 'Service Unavailable' });

    expect(component.startNode).toBe(4);
    expect(component.destinationNode).toBe(8);
    expect(component.isSending).toBe(false);
    expect(component.errorMessage).toContain('503');
  });
});
