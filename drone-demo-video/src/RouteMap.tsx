import React from "react";
import {AbsoluteFill, useCurrentFrame, useVideoConfig} from "remotion";
import {flightData} from "./flight-data";

export const RouteMap: React.FC = () => {
  const frame = useCurrentFrame();
  const {fps} = useVideoConfig();
  const progress = Math.min(1, frame / (7.5 * fps));
  const time = progress * flightData.seconds;
  const nextIndex = flightData.poses.findIndex(p => p[0] >= time);
  const index = nextIndex < 0 ? flightData.poses.length - 1 : nextIndex;
  const pose = flightData.poses[index];
  const flown = flightData.poses.slice(0, index + 1);
  const [tankEast, tankNorth] = flightData.tank.axis_xy_m;
  const radius = flightData.tank.radius_m;
  const points = [...flightData.planned, ...flightData.poses.map(p => p.slice(1, 3)),
    [tankEast-radius, tankNorth-radius], [tankEast+radius, tankNorth+radius]];
  const eastMin = Math.min(...points.map(p => p[0])) - 2.5;
  const eastMax = Math.max(...points.map(p => p[0])) + 2.5;
  const northMin = Math.min(...points.map(p => p[1])) - 2.5;
  const northMax = Math.max(...points.map(p => p[1])) + 2.5;
  const scale = Math.min(830 / (eastMax - eastMin), 710 / (northMax - northMin));
  const xy = (east: number, north: number) => [
    70 + (east-eastMin)*scale,
    790 - (north-northMin)*scale,
  ];
  const line = (rows: number[][]) => rows.map(p => xy(p[0],p[1]).join(",")).join(" ");
  const tank = xy(...flightData.tank.axis_xy_m as [number, number]);
  const pad = xy(...flightData.pad as [number, number]);
  const drone = xy(pose[1],pose[2]);
  return <AbsoluteFill style={{background:"#091416",color:"#f6f5eb",padding:"44px 40px",boxSizing:"border-box",fontFamily:"Arial, sans-serif"}}>
    <div style={{fontSize:19,color:"#97f5cd",letterSpacing:3}}>RECORDED FLIGHT · ACCELERATED REPLAY</div>
    <div style={{fontSize:48,fontWeight:800,letterSpacing:-3,marginTop:16}}>See the actual route.</div>
    <div style={{fontSize:23,color:"#b7cbc3",marginTop:12}}>Two survey stops. Return to the same pad.</div>
    <svg viewBox="0 0 972 880" style={{width:1000,height:1000,marginTop:16,background:"#102125",borderRadius:20}}>
      <defs><pattern id="grid" width={scale} height={scale} patternUnits="userSpaceOnUse"><path d={`M ${scale} 0 L 0 0 0 ${scale}`} fill="none" stroke="#233b3e" strokeWidth="1"/></pattern></defs>
      <rect width="972" height="880" fill="url(#grid)"/>
      <circle cx={tank[0]} cy={tank[1]} r={flightData.tank.radius_m*scale} fill="#36565d" stroke="#68858c" strokeWidth={3}/>
      <text x={tank[0]} y={tank[1]} textAnchor="middle" fill="#f6f5eb" fontSize={34} fontWeight={700}>TK-101</text>
      <polyline points={line(flightData.planned)} fill="none" stroke="#f0b85c" strokeWidth={5} strokeDasharray="14 12" strokeLinejoin="round"/>
      <polyline points={line(flown.map(p=>p.slice(1,3)))} fill="none" stroke="#97f5cd" strokeWidth={8} strokeLinecap="round" strokeLinejoin="round"/>
      <rect x={pad[0]-16} y={pad[1]-16} width={32} height={32} fill="#f0b85c" stroke="#091416" strokeWidth={3}/>
      <text x={pad[0]+25} y={pad[1]+45} fill="#f0b85c" fontSize={30}>LANDING PAD</text>
      <circle cx={drone[0]} cy={drone[1]} r={22} fill="#97f5cd" opacity={.2}/>
      <circle cx={drone[0]} cy={drone[1]} r={10} fill="#fff" stroke="#97f5cd" strokeWidth={4}/>
      <text x="36" y="52" fill="#f6f5eb" fontSize={32}>Flight time {time.toFixed(1)} s</text>
      <text x="36" y="94" fill="#b7cbc3" fontSize={28}>Height {pose[3].toFixed(1)} m · North ↑</text>
      <text x="36" y="841" fill="#b7cbc3" fontSize={25}>1 m grid · simulator ground-truth positions</text>
    </svg>
    <div style={{display:"flex",gap:40,marginTop:12,fontSize:24}}>
      <span style={{color:"#f0b85c"}}>– – Planned</span><span style={{color:"#97f5cd"}}>━━ Flown</span><span>● Drone</span>
    </div>
  </AbsoluteFill>;
};
