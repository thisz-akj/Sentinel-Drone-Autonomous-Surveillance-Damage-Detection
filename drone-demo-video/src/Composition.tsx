import React from "react";
import {AbsoluteFill,CanvasImage,Composition,Sequence,staticFile,useVideoConfig} from "remotion";
import {RouteMap} from "./RouteMap";
import {Video} from "@remotion/media";
const bg="#091416",green="#97f5cd";
const Panel: React.FC<{file:string;start:number;label:string;speed?:number}>=({file,start,label,speed=1})=>{
 const {fps}=useVideoConfig();
 return <div style={{height:"100%",position:"relative",overflow:"hidden",borderRadius:16,background:"#152427"}}>
 <Video src={staticFile(file)} trimBefore={start*fps} playbackRate={speed} muted style={{width:"100%",height:"100%",objectFit:"cover"}}/>
 <div style={{position:"absolute",bottom:12,left:12,fontSize:19,padding:10,background:bg,borderRadius:6}}>{label}</div></div>;
};
const Scene: React.FC<{title:string;detail:string;start:number;left:string;ls:number;ll:string;right:string;rs:number;rl:string}>=p=>
<AbsoluteFill style={{padding:"44px 40px 36px",background:bg,boxSizing:"border-box"}}>
 <div style={{fontSize:19,color:green,letterSpacing:3,fontWeight:700}}>AUTONOMOUS INSPECTION · SIMULATION</div>
 <div style={{fontSize:48,fontWeight:800,whiteSpace:"pre-line",lineHeight:1.02,letterSpacing:-3,marginTop:16,height:104}}>{p.title}</div>
 <div style={{fontSize:23,color:"#c0d0c9",marginBottom:18}}>{p.detail}</div>
 <div style={{height:790}}><Panel file="follow-fluid.mp4" start={p.start} label="Gazebo capture · motion-smoothed"/></div>
 <div style={{display:"grid",gridTemplateColumns:"1fr 1fr",gap:14,height:260,marginTop:14}}>
 <Panel file={p.left} start={p.ls} label={p.ll} speed={2}/><Panel file={p.right} start={p.rs} label={p.rl} speed={2}/></div>
</AbsoluteFill>;
const Rust=()=> <AbsoluteFill style={{padding:"44px 40px",background:bg,boxSizing:"border-box"}}>
 <div style={{fontSize:19,color:green,letterSpacing:3}}>SEE IT. CONFIRM IT. RECORD IT.</div>
 <div style={{fontSize:52,fontWeight:800,lineHeight:1.02,letterSpacing:-3,marginTop:30}}>Rust becomes<br/>a finding.</div>
 <CanvasImage src={staticFile("photos/rust.jpg")} style={{width:1000,height:940,objectFit:"cover",borderRadius:18,marginTop:24}}/>
 <div style={{fontSize:24,marginTop:30}}>Segmentation + repeat observation</div>
 <div style={{fontSize:24,color:"#b7cbc3",marginTop:20}}>TK-101 · location-tagged image evidence</div>
 <div style={{fontSize:18,color:"#839b92",marginTop:22}}>Simulated surface rust · candidate requires review</div>
</AbsoluteFill>;
const Finish=()=> <AbsoluteFill style={{padding:"44px 40px",background:bg,boxSizing:"border-box"}}>
 <div style={{fontSize:19,color:green,letterSpacing:2}}>PX4 + GAZEBO + COMPUTER VISION</div>
 <div style={{fontSize:52,fontWeight:800,lineHeight:1.02,letterSpacing:-3,marginTop:22}}>Inspect.<br/>Navigate.<br/>Come home.</div>
 <div style={{height:740,marginTop:24}}><Panel file="follow-fluid.mp4" start={59} label="Returned to the AprilTag pad"/></div>
 <div style={{fontSize:40,fontWeight:700,color:green,marginTop:24}}>4.22 cm landing error</div>
 <div style={{fontSize:24,color:"#bdd0c8",marginTop:14}}>Measured in this two-stop SITL demo</div>
 <div style={{fontSize:24,marginTop:20}}>Azad Kumar Jha · Building autonomous systems</div>
</AbsoluteFill>;
export const Demo=()=>{
 const {fps}=useVideoConfig();
 return <AbsoluteFill style={{color:"#f6f5eb",fontFamily:"Arial, sans-serif",background:bg}}>
 <Sequence durationInFrames={5*fps} premountFor={fps}><Scene title={"A drone that\nspots rust."} detail="From takeoff to touchdown." start={0} left="forward-web.mp4" ls={52} ll="Inspection camera" right="down-web.mp4" rs={98} rl="Dock camera"/></Sequence>
 <Sequence from={5*fps} durationInFrames={8*fps} premountFor={fps}><RouteMap/></Sequence>
 <Sequence from={13*fps} durationInFrames={6*fps} premountFor={fps}><Rust/></Sequence>
 <Sequence from={19*fps} durationInFrames={6*fps} premountFor={fps}><Scene title={"Room to\nmanoeuvre."} detail="Lidar buffer + predictive steering + aisle overflight." start={30} left="lidar-web.mp4" ls={72} ll="Lidar buffer" right="forward-web.mp4" rs={80} rl="Inspection camera"/></Sequence>
 <Sequence from={25*fps} durationInFrames={7*fps} premountFor={fps}><Scene title={"Find the pad.\nAlign. Land."} detail="Downward vision guides the final approach." start={46} left="down-web.mp4" ls={96} ll="Dock camera" right="lidar-web.mp4" rs={98} rl="Lidar buffer"/></Sequence>
 <Sequence from={32*fps} durationInFrames={5*fps} premountFor={fps}><Finish/></Sequence>
 </AbsoluteFill>;
};
export const MyComposition=()=> <Composition id="DroneDemo" component={Demo} durationInFrames={1110} fps={30} width={1080} height={1350}/>;
