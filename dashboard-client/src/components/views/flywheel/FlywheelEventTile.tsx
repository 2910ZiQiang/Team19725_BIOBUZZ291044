import React, { useCallback, useEffect, useRef } from 'react';

import AutoFitCanvas from '@/components/Canvas/AutoFitCanvas';
import type { ChartStyle } from '@/flywheel/chart';
import { SIDE_LABEL } from '@/flywheel/constants';
import { describeEvent, drawEventChart } from '@/flywheel/eventChart';
import { EVENT_KIND_LABEL, formatClock, formatElapsed } from '@/flywheel/format';
import type { FlywheelEvent } from '@/flywheel/types';

type FlywheelEventTileProps = {
  event: FlywheelEvent;
  style: ChartStyle;
  /** ms between the flywheel spin-up start and this event */
  relativeT: number;
};

/**
 * One frozen event card. The zoom is drawn once when the event is complete and
 * only redrawn on a canvas resize, so a finished event never costs frame time.
 */
function FlywheelEventTile({ event, style, relativeT }: FlywheelEventTileProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (canvas === null) {
      return;
    }
    drawEventChart(canvas, event, style);
  }, [event, style]);

  useEffect(() => {
    draw();
  }, [draw]);

  return (
    <div className="flex flex-col rounded border border-gray-200 p-2 dark:border-slate-700">
      <div className="flex items-baseline justify-between gap-2">
        <span className="text-sm font-medium">{EVENT_KIND_LABEL[event.kind]}</span>
        <span className="text-xs opacity-70">
          {SIDE_LABEL[event.side]} · {formatClock(event.tStart)} · 开转后{' '}
          {formatElapsed(relativeT)}
        </span>
      </div>
      <div className="mt-1">
        <AutoFitCanvas
          ref={canvasRef}
          onResize={draw}
          containerHeight="120px"
        />
      </div>
      <div className="mt-1 text-xs leading-5 opacity-80">
        {describeEvent(event).map((line, index) => (
          <div key={index}>{line}</div>
        ))}
      </div>
    </div>
  );
}

export default React.memo(FlywheelEventTile);
