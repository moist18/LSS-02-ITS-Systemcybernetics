import React from 'react';
import { useTelemetry } from '../context/TelemetryContext';

const clampPercent = (value) => Math.max(0, Math.min(100, Number(value) || 0));

const usageColor = (value, baseColor) => {
  if (value >= 85) return 'bg-rose-500';
  if (value >= 65) return 'bg-amber-500';
  return baseColor;
};

function UsageRow({ label, value, color }) {
  const barColor = usageColor(value, color);

  return (
    <div className="flex items-center gap-2 text-[10px] text-slate-500 dark:text-slate-400 font-medium">
      <span className="w-8 font-bold text-slate-700 dark:text-slate-300">{label}</span>
      <div className="flex-1 bg-slate-100 dark:bg-slate-800 h-1.5 rounded-full overflow-hidden">
        <div
          className={`h-full rounded-full transition-all duration-500 ${barColor}`}
          style={{ width: `${value}%` }}
        ></div>
      </div>
      <span className="font-mono text-slate-800 dark:text-slate-200 font-bold w-10 text-right">
        {value.toFixed(1)}%
      </span>
    </div>
  );
}

export default function PodCoolingCard() {
  const { telemetry } = useTelemetry();

  const env = telemetry?.environment || {};
  const cpuUsage = clampPercent(env.cpu_usage_percent);
  const gpuUsage = clampPercent(env.gpu_usage_percent);
  const peakUsage = Math.max(cpuUsage, gpuUsage);
  const isHighLoad = peakUsage >= 85;

  return (
    <div className="bg-white dark:bg-[#151921] rounded-3xl p-4 shadow-cockpit border border-slate-200/50 dark:border-slate-800 flex flex-col gap-2 transition-colors">
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-2.5 min-w-0">
          <div className="w-8 h-8 shrink-0 rounded-xl bg-sky-50 text-sky-600 dark:bg-sky-950/50 dark:text-sky-400 flex items-center justify-center">
            <span className="material-symbols-outlined text-base">developer_board</span>
          </div>
          <div className="min-w-0">
            <h3 className="text-xs font-bold text-slate-900 dark:text-white truncate">Jetson Compute</h3>
            <p className="text-[10px] text-slate-400 dark:text-slate-500 truncate">
              Orin SoC · CPU &amp; GPU utilization
            </p>
          </div>
        </div>
        <span
          className={`shrink-0 rounded-full px-2 py-0.5 text-[9px] font-mono font-bold border ${
            isHighLoad
              ? 'bg-rose-50 text-rose-600 border-rose-200 dark:bg-rose-950/40 dark:text-rose-300 dark:border-rose-900/60'
              : 'bg-emerald-50 text-emerald-600 border-emerald-200 dark:bg-emerald-950/40 dark:text-emerald-300 dark:border-emerald-900/60'
          }`}
        >
          {isHighLoad ? 'HIGH LOAD' : 'NOMINAL'}
        </span>
      </div>

      <div className="space-y-2.5 pt-1">
        <UsageRow label="CPU" value={cpuUsage} color="bg-sky-500" />
        <UsageRow label="GPU" value={gpuUsage} color="bg-violet-500" />
      </div>
    </div>
  );
}
