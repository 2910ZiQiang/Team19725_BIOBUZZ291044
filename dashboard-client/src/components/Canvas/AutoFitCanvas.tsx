import React from 'react';

export type AutoFitCanvasProps = {
  /** called after the canvas backing store was resized -- redraw here */
  onResize?: () => void;
  /** css height of the container, defaults to '100%' */
  containerHeight?: string;
};

type InnerProps = AutoFitCanvasProps & {
  innerRef: React.RefObject<HTMLCanvasElement>;
};

/**
 * Container sized canvas: the backing store always matches the container size
 * times the device pixel ratio, and `onResize` fires on every size change so the
 * owner can redraw. The forwarded ref points at the canvas element itself.
 */
class AutoFitCanvas extends React.Component<InnerProps> {
  private readonly containerRef: React.RefObject<HTMLDivElement>;

  private readonly resizeObserver: ResizeObserver;

  constructor(props: InnerProps) {
    super(props);

    this.resize = this.resize.bind(this);

    this.containerRef = React.createRef<HTMLDivElement>();
    this.resizeObserver = new ResizeObserver((entries) => {
      for (const entry of entries) {
        if (entry.target === this.containerRef.current) {
          this.resize();
        }
      }
    });
  }

  componentDidMount(): void {
    this.resize();

    if (this.containerRef.current !== null) {
      this.resizeObserver.observe(this.containerRef.current);
    }
  }

  componentWillUnmount(): void {
    this.resizeObserver.disconnect();
  }

  resize(): void {
    const canvas = this.props.innerRef.current;
    const container = this.containerRef.current;
    if (canvas === null || container === null) {
      return;
    }
    const ratio = window.devicePixelRatio || 1;
    canvas.width = container.clientWidth * ratio;
    canvas.height = container.clientHeight * ratio;

    canvas.style.width = `${canvas.width / ratio}px`;
    canvas.style.height = `${canvas.height / ratio}px`;

    this.props.onResize?.();
  }

  render(): JSX.Element {
    return (
      <div
        style={{ width: '100%', height: this.props.containerHeight ?? '100%' }}
        ref={this.containerRef}
      >
        <canvas ref={this.props.innerRef} />
      </div>
    );
  }
}

const ForwardedAutoFitCanvas = React.forwardRef<
  HTMLCanvasElement,
  AutoFitCanvasProps
>((props, ref) => (
  <AutoFitCanvas
    innerRef={ref as React.RefObject<HTMLCanvasElement>}
    {...props}
  />
));
ForwardedAutoFitCanvas.displayName = 'AutoFitCanvas';

export default ForwardedAutoFitCanvas;
