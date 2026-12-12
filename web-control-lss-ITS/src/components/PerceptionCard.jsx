import React, { useState, useEffect, useRef, useCallback } from 'react';
import { useTelemetry } from '../context/TelemetryContext';

// ── Perception modes ────────────────────────────────────────────────────────
const PERCEPTION_MODES = [
  { id: 'camera', label: 'Camera CV', icon: 'videocam', color: 'sky' },
  { id: 'lidar',  label: 'LiDAR 3D',  icon: 'radar',    color: 'violet' },
];

export default function PerceptionCard({ className = '' }) {
  const { telemetry } = useTelemetry();

  // Control and display state
  const [isFullscreen, setIsFullscreen]     = useState(false);
  const [perceptionMode, setPerceptionMode] = useState('camera'); // 'camera' | 'lidar'
  const [liveStreamUrl, setLiveStreamUrl]   = useState('');
  const [liveStreamError, setLiveStreamError] = useState(false);
  const [lidarStreamUrl, setLidarStreamUrl] = useState('');
  const [lidarStreamError, setLidarStreamError] = useState(false);

  const cardContainerRef = useRef(null);
  const liveImgRef       = useRef(null);
  const lidarImgRef      = useRef(null);

  // Fallback backend URL detection for live ROS streams
  useEffect(() => {
    const host = window.location.hostname || 'localhost';
    setLiveStreamUrl(`http://${host}:8000/api/telemetry/vision/stream`);
    setLidarStreamUrl(`http://${host}:8000/api/telemetry/lidar/stream`);
  }, []);

  // ── Live CV data from visionDepth.py via ROS subscribers ──────────────────
  const rawYaw             = telemetry?.detections?.raw_yaw              ?? 1500;
  const depthDistanceM     = telemetry?.detections?.depth_distance_m     ?? -1.0;
  const objectDetected     = telemetry?.detections?.object_detected      ?? false;
  const leftBuoyScore      = telemetry?.detections?.left_buoy_score      ?? 0.0;
  const rightBuoyScore     = telemetry?.detections?.right_buoy_score     ?? 0.0;
  const visionFps          = telemetry?.detections?.vision_fps           ?? 0.0;
  const visionStreamActive = telemetry?.detections?.vision_stream_active ?? false;

  // ── Live LiDAR data from Livox via ROS subscribers ────────────────────────
  const lidarStreamActive  = telemetry?.lidar?.stream_active             ?? false;
  const lidarFps           = telemetry?.lidar?.fps                       ?? 0.0;
  const lidarPointCount    = telemetry?.lidar?.point_count               ?? 0;
  const lidarMaxRange      = telemetry?.lidar?.max_range_m               ?? 0.0;
  const lidarMinRange      = telemetry?.lidar?.min_range_m               ?? 0.0;
  const lidarDetectedObj   = telemetry?.lidar?.detected_objects          ?? 0;

  // Derive steering direction from raw_yaw (mid=1500, range 1000-2000)
  const yawDeviation = rawYaw - 1500;  // negative = left, positive = right

  // Live signal checks
  const hasLiveSignal   = visionStreamActive && !liveStreamError;
  const hasLidarSignal  = lidarStreamActive  && !lidarStreamError;
  const activeModeData  = PERCEPTION_MODES.find(m => m.id === perceptionMode);

  const liveSteeringCmd =
    Math.abs(yawDeviation) < 60
      ? 'ON COURSE'
      : yawDeviation < 0
      ? 'TURN LEFT'
      : 'TURN RIGHT';

  // Snapshot capture handler — grabs current live frame from either mode
  const handleCaptureSnapshot = useCallback(() => {
    const img = perceptionMode === 'camera' ? liveImgRef.current : lidarImgRef.current;
    if (!img || !img.naturalWidth) return;
    try {
      const canvas = document.createElement('canvas');
      canvas.width  = img.naturalWidth;
      canvas.height = img.naturalHeight;
      canvas.getContext('2d').drawImage(img, 0, 0);
      const dataUrl = canvas.toDataURL('image/png');
      const link    = document.createElement('a');
      const label   = perceptionMode === 'camera' ? 'CV' : 'LiDAR';
      link.download = `LSS02_Perception_${label}_${Date.now()}.png`;
      link.href     = dataUrl;
      link.click();
    } catch (err) {
      console.error('Failed to capture snapshot:', err);
    }
  }, [perceptionMode]);

  // Fullscreen toggle
  const toggleFullscreen = useCallback(() => {
    setIsFullscreen((prev) => !prev);
  }, []);

  return (
    <div
      ref={cardContainerRef}
      className={`bg-white dark:bg-[#151921] rounded-3xl p-4 sm:p-5 shadow-cockpit border border-slate-200/50 dark:border-slate-800 flex flex-col justify-between gap-3 transition-all duration-300 ${
        isFullscreen ? 'fixed inset-4 z-50 overflow-y-auto max-w-7xl mx-auto backdrop-blur-xl' : 'flex-1'
      } ${className}`}
    >
      {/* 1. CARD HEADER */}
      <div className="flex items-center justify-between">
        <div className="flex items-center gap-2.5">
          {/* Dynamic icon based on active mode */}
          <div className={`w-8 h-8 rounded-xl flex items-center justify-center transition-colors ${
            perceptionMode === 'camera'
              ? 'bg-sky-50 dark:bg-sky-950/60 border border-sky-100 dark:border-sky-800/60 text-sky-600 dark:text-sky-400'
              : 'bg-violet-50 dark:bg-violet-950/60 border border-violet-100 dark:border-violet-800/60 text-violet-500 dark:text-violet-400'
          }`}>
            <span className="material-symbols-outlined text-base">
              {activeModeData?.icon}
            </span>
          </div>
          <div>
            <h3 className="text-xs font-bold text-slate-900 dark:text-white uppercase tracking-wider flex items-center gap-2">
              <span>Perception{' '}
                {perceptionMode === 'camera' ? 'Computer Vision' : 'LiDAR 3D Livox'}
              </span>
              {/* Live / No Signal badge */}
              {perceptionMode === 'camera' ? (
                <span className={`inline-flex items-center gap-1 text-[8.5px] font-mono px-2 py-0.5 rounded-full border ${
                  hasLiveSignal
                    ? 'bg-emerald-50 dark:bg-emerald-950/60 text-emerald-600 dark:text-emerald-400 border-emerald-200 dark:border-emerald-800/50'
                    : 'bg-rose-50 dark:bg-rose-950/60 text-rose-600 dark:text-rose-400 border-rose-200 dark:border-rose-800/50'
                }`}>
                  <span className={`w-1.5 h-1.5 rounded-full ${hasLiveSignal ? 'bg-emerald-500 animate-pulse' : 'bg-rose-500 animate-ping'}`} />
                  {hasLiveSignal ? `LIVE ${visionFps.toFixed(1)} FPS` : 'NO SIGNAL'}
                </span>
              ) : (
                <span className={`inline-flex items-center gap-1 text-[8.5px] font-mono px-2 py-0.5 rounded-full border ${
                  hasLidarSignal
                    ? 'bg-emerald-50 dark:bg-emerald-950/60 text-emerald-600 dark:text-emerald-400 border-emerald-200 dark:border-emerald-800/50'
                    : 'bg-rose-50 dark:bg-rose-950/60 text-rose-600 dark:text-rose-400 border-rose-200 dark:border-rose-800/50'
                }`}>
                  <span className={`w-1.5 h-1.5 rounded-full ${hasLidarSignal ? 'bg-emerald-500 animate-pulse' : 'bg-rose-500 animate-ping'}`} />
                  {hasLidarSignal ? `LIVE ${lidarFps.toFixed(1)} FPS` : 'NO SIGNAL'}
                </span>
              )}
            </h3>
            <p className="text-[9.5px] text-slate-400 dark:text-slate-500">
              {perceptionMode === 'camera'
                ? 'YOLOv8s-TRT • Dual Buoy Gate Tracking • /robot/vision/navigation'
                : 'Livox MID-360 • 3D Point Cloud Viz • /robot/lidar/pointcloud'}
            </p>
          </div>
        </div>

        {/* Header Right: Mode Switch Toggle + Fullscreen */}
        <div className="flex items-center gap-1.5">
          {/* ── Perception Mode Toggle ── */}
          <div className="flex items-center gap-0.5 bg-slate-100 dark:bg-slate-800 rounded-xl p-0.5 border border-slate-200 dark:border-slate-700">
            {PERCEPTION_MODES.map((mode) => {
              const isActive = perceptionMode === mode.id;
              return (
                <button
                  key={mode.id}
                  type="button"
                  onClick={() => setPerceptionMode(mode.id)}
                  title={`Switch to ${mode.label}`}
                  className={`flex items-center gap-1 h-6 px-2 rounded-lg text-[9px] font-mono font-bold transition-all ${
                    isActive
                      ? mode.id === 'camera'
                        ? 'bg-sky-500 text-white shadow-sm'
                        : 'bg-violet-500 text-white shadow-sm'
                      : 'text-slate-500 dark:text-slate-400 hover:text-slate-700 dark:hover:text-slate-200'
                  }`}
                >
                  <span className="material-symbols-outlined text-xs">{mode.icon}</span>
                  <span className="hidden sm:inline">{mode.label}</span>
                </button>
              );
            })}
          </div>

          {/* Fullscreen button */}
          <button
            type="button"
            onClick={toggleFullscreen}
            className="w-7 h-7 rounded-lg bg-slate-100 dark:bg-slate-800 hover:bg-slate-200 dark:hover:bg-slate-700 text-slate-600 dark:text-slate-300 flex items-center justify-center transition-colors"
            title={isFullscreen ? 'Exit Fullscreen' : 'Expand Fullscreen'}
          >
            <span className="material-symbols-outlined text-sm">
              {isFullscreen ? 'fullscreen_exit' : 'fullscreen'}
            </span>
          </button>
        </div>
      </div>

      {/* 2. VIEWPORT — switches between Camera CV and LiDAR 3D */}
      <div className="relative w-full flex-1 min-h-[220px] sm:min-h-[260px] rounded-2xl overflow-hidden border border-slate-800/60 shadow-inner group bg-slate-950">

        {/* ══════════ CAMERA CV MODE ══════════ */}
        {perceptionMode === 'camera' && (
          <>
            {/* Live ROS Video Stream */}
            {hasLiveSignal && (
              <img
                ref={liveImgRef}
                src={liveStreamUrl}
                alt="ROS Live Vision Stream — visionDepth.py"
                className="w-full h-full object-cover"
                onError={() => setLiveStreamError(true)}
              />
            )}

            {/* NO SIGNAL STATE */}
            {!hasLiveSignal && (
              <div className="absolute inset-0 flex flex-col items-center justify-center p-6 bg-[#080d16] select-none overflow-hidden">
                {/* Background Grid */}
                <div
                  className="absolute inset-0 opacity-15 pointer-events-none"
                  style={{
                    backgroundImage: 'linear-gradient(rgba(56, 189, 248, 0.15) 1px, transparent 1px), linear-gradient(90deg, rgba(56, 189, 248, 0.15) 1px, transparent 1px)',
                    backgroundSize: '24px 24px',
                  }}
                />
                {/* CRT Scanlines */}
                <div
                  className="absolute inset-0 opacity-25 pointer-events-none"
                  style={{ backgroundImage: 'repeating-linear-gradient(0deg, transparent, transparent 2px, rgba(0,0,0,0.4) 2px, rgba(0,0,0,0.4) 4px)' }}
                />
                {/* Corner HUD brackets */}
                <div className="absolute top-3 left-3 w-4 h-4 border-t-2 border-l-2 border-rose-500/60" />
                <div className="absolute top-3 right-3 w-4 h-4 border-t-2 border-r-2 border-rose-500/60" />
                <div className="absolute bottom-3 left-3 w-4 h-2 border-b-2 border-l-2 border-rose-500/60" />
                <div className="absolute bottom-3 right-3 w-4 h-2 border-b-2 border-r-2 border-rose-500/60" />

                <div className="relative z-10 flex flex-col items-center text-center max-w-sm">
                  <div className="relative mb-3">
                    <div className="w-14 h-14 rounded-2xl bg-rose-500/10 border border-rose-500/30 flex items-center justify-center text-rose-500 shadow-lg shadow-rose-950/50">
                      <span className="material-symbols-outlined text-3xl animate-pulse">videocam_off</span>
                    </div>
                    <span className="absolute -top-1 -right-1 flex h-3 w-3">
                      <span className="animate-ping absolute inline-flex h-full w-full rounded-full bg-rose-400 opacity-75" />
                      <span className="relative inline-flex rounded-full h-3 w-3 bg-rose-500" />
                    </span>
                  </div>
                  <h4 className="text-white font-mono font-black text-base tracking-[0.25em] uppercase">NO SIGNAL</h4>
                  <p className="text-[10.5px] font-mono text-slate-400 mt-1">
                    Awaiting Computer Vision stream from <span className="text-rose-400 font-semibold">visionDepth.py</span>
                  </p>
                  <div className="mt-3 px-3 py-2 rounded-xl bg-slate-900/80 border border-slate-800 text-[9.5px] font-mono text-left w-full space-y-1">
                    <div className="flex items-center justify-between text-slate-400">
                      <span>TOPIC:</span><span className="text-sky-300 font-bold">/robot/vision/navigation</span>
                    </div>
                    <div className="flex items-center justify-between text-slate-400">
                      <span>FORMAT:</span><span className="text-slate-300">sensor_msgs/CompressedImage</span>
                    </div>
                    <div className="flex items-center justify-between text-slate-400">
                      <span>STATUS:</span>
                      <span className="text-rose-400 font-bold flex items-center gap-1">
                        <span className="w-1.5 h-1.5 rounded-full bg-rose-500 animate-pulse" />
                        DISCONNECTED / OFFLINE
                      </span>
                    </div>
                  </div>
                  <div className="flex items-center gap-2 mt-4">
                    <button
                      type="button"
                      onClick={() => setLiveStreamError(false)}
                      className="px-3 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 border border-slate-700 hover:border-sky-500 text-white text-[10px] font-mono font-bold flex items-center gap-1.5 transition-all shadow-sm"
                    >
                      <span className="material-symbols-outlined text-xs">sync</span>
                      <span>RETRY STREAM</span>
                    </button>
                  </div>
                </div>
              </div>
            )}

            {/* Top quick controls bar */}
            {hasLiveSignal && (
              <div className="absolute top-2 left-2 flex items-center gap-1 z-10 opacity-80 group-hover:opacity-100 transition-opacity">
                <button
                  type="button"
                  onClick={handleCaptureSnapshot}
                  className="h-5 px-2 rounded-md bg-slate-900/80 backdrop-blur-md border border-white/10 text-white text-[9.5px] font-mono flex items-center gap-1 hover:bg-slate-800 hover:text-sky-300"
                >
                  <span className="material-symbols-outlined text-xs">photo_camera</span>
                  <span>SNAPSHOT</span>
                </button>
              </div>
            )}

            {/* Bottom Telemetry Strip */}
            <div className="absolute bottom-2 left-2 right-2 flex items-center justify-between text-[9px] font-mono text-white/80 bg-slate-950/80 backdrop-blur-md px-3 py-1 rounded-lg border border-white/10 pointer-events-none">
              {hasLiveSignal ? (
                <>
                  <div className="flex items-center gap-3">
                    <span className={`flex items-center gap-1 font-bold ${objectDetected ? 'text-emerald-400' : 'text-slate-500'}`}>
                      <span className={`w-1.5 h-1.5 rounded-full ${objectDetected ? 'bg-emerald-400 animate-pulse' : 'bg-slate-600'}`} />
                      {objectDetected ? 'OBJ DET' : 'NO DET'}
                    </span>
                    <span>YAW: <strong className={liveSteeringCmd === 'ON COURSE' ? 'text-emerald-400' : 'text-orange-400'}>{rawYaw}</strong></span>
                    <span>DEV: <strong className="text-sky-300">{yawDeviation > 0 ? '+' : ''}{yawDeviation}</strong></span>
                  </div>
                  <div className="flex items-center gap-3">
                    <span>DEPTH: <strong className={depthDistanceM > 0 ? 'text-amber-300' : 'text-slate-500'}>
                      {depthDistanceM > 0 ? `${depthDistanceM.toFixed(1)}m` : 'N/A'}
                    </strong></span>
                    <span>L-SCR: <strong className="text-sky-300">{leftBuoyScore.toFixed(1)}</strong></span>
                    <span>R-SCR: <strong className="text-sky-300">{rightBuoyScore.toFixed(1)}</strong></span>
                  </div>
                </>
              ) : (
                <div className="flex items-center justify-between w-full">
                  <span className="flex items-center gap-1.5 text-rose-400 font-bold">
                    <span className="w-1.5 h-1.5 rounded-full bg-rose-500 animate-pulse" />
                    FEED OFFLINE
                  </span>
                  <span className="text-slate-400">STANDBY FOR /robot/vision/navigation</span>
                </div>
              )}
            </div>
          </>
        )}

        {/* ══════════ LIDAR 3D MODE ══════════ */}
        {perceptionMode === 'lidar' && (
          <>
            {/* Live LiDAR Rendered Stream */}
            {hasLidarSignal && (
              <img
                ref={lidarImgRef}
                src={lidarStreamUrl}
                alt="ROS Live LiDAR 3D Stream — Livox MID-360"
                className="w-full h-full object-cover"
                onError={() => setLidarStreamError(true)}
              />
            )}

            {/* NO SIGNAL STATE — LiDAR */}
            {!hasLidarSignal && (
              <div className="absolute inset-0 flex flex-col items-center justify-center p-6 select-none overflow-hidden" style={{ background: '#050812' }}>
                {/* Grid bg */}
                <div
                  className="absolute inset-0 opacity-20 pointer-events-none"
                  style={{
                    backgroundImage: 'linear-gradient(rgba(139,92,246,0.2) 1px, transparent 1px), linear-gradient(90deg, rgba(139,92,246,0.2) 1px, transparent 1px)',
                    backgroundSize: '28px 28px',
                  }}
                />
                {/* Scanlines */}
                <div
                  className="absolute inset-0 opacity-20 pointer-events-none"
                  style={{ backgroundImage: 'repeating-linear-gradient(0deg, transparent, transparent 2px, rgba(0,0,0,0.5) 2px, rgba(0,0,0,0.5) 4px)' }}
                />
                {/* HUD brackets — violet */}
                <div className="absolute top-3 left-3 w-4 h-4 border-t-2 border-l-2 border-violet-500/60" />
                <div className="absolute top-3 right-3 w-4 h-4 border-t-2 border-r-2 border-violet-500/60" />
                <div className="absolute bottom-3 left-3 w-4 h-2 border-b-2 border-l-2 border-violet-500/60" />
                <div className="absolute bottom-3 right-3 w-4 h-2 border-b-2 border-r-2 border-violet-500/60" />

                <div className="relative z-10 flex flex-col items-center text-center max-w-sm">
                  <div className="relative mb-3">
                    <div className="w-14 h-14 rounded-2xl bg-violet-500/10 border border-violet-500/30 flex items-center justify-center text-violet-400 shadow-lg shadow-violet-950/50">
                      <span className="material-symbols-outlined text-3xl animate-pulse">radar</span>
                    </div>
                    <span className="absolute -top-1 -right-1 flex h-3 w-3">
                      <span className="animate-ping absolute inline-flex h-full w-full rounded-full bg-violet-400 opacity-75" />
                      <span className="relative inline-flex rounded-full h-3 w-3 bg-violet-500" />
                    </span>
                  </div>
                  <h4 className="text-white font-mono font-black text-base tracking-[0.25em] uppercase">NO SIGNAL</h4>
                  <p className="text-[10.5px] font-mono text-slate-400 mt-1">
                    Awaiting LiDAR 3D stream from <span className="text-violet-400 font-semibold">Livox MID-360</span>
                  </p>
                  <div className="mt-3 px-3 py-2 rounded-xl bg-slate-900/80 border border-slate-800 text-[9.5px] font-mono text-left w-full space-y-1">
                    <div className="flex items-center justify-between text-slate-400">
                      <span>TOPIC:</span><span className="text-violet-300 font-bold">/robot/lidar/pointcloud</span>
                    </div>
                    <div className="flex items-center justify-between text-slate-400">
                      <span>FORMAT:</span><span className="text-slate-300">sensor_msgs/PointCloud2</span>
                    </div>
                    <div className="flex items-center justify-between text-slate-400">
                      <span>SENSOR:</span><span className="text-slate-300">Livox MID-360</span>
                    </div>
                    <div className="flex items-center justify-between text-slate-400">
                      <span>STATUS:</span>
                      <span className="text-rose-400 font-bold flex items-center gap-1">
                        <span className="w-1.5 h-1.5 rounded-full bg-rose-500 animate-pulse" />
                        DISCONNECTED / OFFLINE
                      </span>
                    </div>
                  </div>
                  <div className="flex items-center gap-2 mt-4">
                    <button
                      type="button"
                      onClick={() => setLidarStreamError(false)}
                      className="px-3 py-1.5 rounded-lg bg-slate-800 hover:bg-slate-700 border border-slate-700 hover:border-violet-500 text-white text-[10px] font-mono font-bold flex items-center gap-1.5 transition-all shadow-sm"
                    >
                      <span className="material-symbols-outlined text-xs">sync</span>
                      <span>RETRY STREAM</span>
                    </button>
                  </div>
                </div>
              </div>
            )}

            {/* Top quick controls bar — LiDAR */}
            {hasLidarSignal && (
              <div className="absolute top-2 left-2 flex items-center gap-1 z-10 opacity-80 group-hover:opacity-100 transition-opacity">
                <button
                  type="button"
                  onClick={handleCaptureSnapshot}
                  className="h-5 px-2 rounded-md bg-slate-900/80 backdrop-blur-md border border-white/10 text-white text-[9.5px] font-mono flex items-center gap-1 hover:bg-slate-800 hover:text-violet-300"
                >
                  <span className="material-symbols-outlined text-xs">photo_camera</span>
                  <span>SNAPSHOT</span>
                </button>
              </div>
            )}

            {/* Bottom Telemetry Strip — LiDAR */}
            <div className="absolute bottom-2 left-2 right-2 flex items-center justify-between text-[9px] font-mono text-white/80 bg-slate-950/80 backdrop-blur-md px-3 py-1 rounded-lg border border-white/10 pointer-events-none">
              {hasLidarSignal ? (
                <>
                  <div className="flex items-center gap-3">
                    <span className={`flex items-center gap-1 font-bold ${lidarDetectedObj > 0 ? 'text-emerald-400' : 'text-slate-500'}`}>
                      <span className={`w-1.5 h-1.5 rounded-full ${lidarDetectedObj > 0 ? 'bg-emerald-400 animate-pulse' : 'bg-slate-600'}`} />
                      {lidarDetectedObj > 0 ? `${lidarDetectedObj} OBJ` : 'NO DET'}
                    </span>
                    <span>PTS: <strong className="text-violet-300">{lidarPointCount.toLocaleString()}</strong></span>
                  </div>
                  <div className="flex items-center gap-3">
                    <span>MIN: <strong className="text-sky-300">{lidarMinRange.toFixed(1)}m</strong></span>
                    <span>MAX: <strong className="text-amber-300">{lidarMaxRange.toFixed(1)}m</strong></span>
                  </div>
                </>
              ) : (
                <div className="flex items-center justify-between w-full">
                  <span className="flex items-center gap-1.5 text-rose-400 font-bold">
                    <span className="w-1.5 h-1.5 rounded-full bg-rose-500 animate-pulse" />
                    FEED OFFLINE
                  </span>
                  <span className="text-slate-400">STANDBY FOR /robot/lidar/pointcloud</span>
                </div>
              )}
            </div>
          </>
        )}
      </div>

      {/* 3. COMPACT FOOTER PIPELINE STATUS */}
      <div className="flex items-center justify-between px-3 py-2 rounded-xl bg-slate-50 dark:bg-slate-800/50 border border-slate-100 dark:border-slate-800 text-[9.5px] font-mono text-slate-500 dark:text-slate-400">
        {perceptionMode === 'camera' ? (
          <>
            <span className="flex items-center gap-1.5">
              <span className={`w-1.5 h-1.5 rounded-full ${hasLiveSignal ? 'bg-emerald-500 animate-pulse' : 'bg-rose-500'}`} />
              <span className="font-bold text-slate-700 dark:text-slate-200">
                {hasLiveSignal ? 'TensorRT FP16 • LIVE' : 'TensorRT FP16 • NO SIGNAL'}
              </span>
            </span>
            <span>FPS: <strong className={hasLiveSignal ? 'text-emerald-600 dark:text-emerald-400' : 'text-slate-400'}>
              {hasLiveSignal ? visionFps.toFixed(1) : '0.0'}
            </strong></span>
            <span>DEV: <strong className="text-slate-700 dark:text-slate-300">Jetson Orin</strong></span>
          </>
        ) : (
          <>
            <span className="flex items-center gap-1.5">
              <span className={`w-1.5 h-1.5 rounded-full ${hasLidarSignal ? 'bg-emerald-500 animate-pulse' : 'bg-rose-500'}`} />
              <span className="font-bold text-slate-700 dark:text-slate-200">
                {hasLidarSignal ? 'Livox MID-360 • LIVE' : 'Livox MID-360 • NO SIGNAL'}
              </span>
            </span>
            <span>FPS: <strong className={hasLidarSignal ? 'text-violet-600 dark:text-violet-400' : 'text-slate-400'}>
              {hasLidarSignal ? lidarFps.toFixed(1) : '0.0'}
            </strong></span>
            <span>DEV: <strong className="text-slate-700 dark:text-slate-300">Livox SDK2</strong></span>
          </>
        )}
      </div>
    </div>
  );
}
