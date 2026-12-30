// made from viz/web/front by build.mjs · src 57311c8cbc2506b921114e228d991baf7e58583f6e1c27254ea8eb64632e6fea · js e9d8aa2b4f14f9304fab5b2d7237f95c541eef1ac4d47fee145b0282e4e53c65
var J=Object.defineProperty;var K=Object.getOwnPropertyDescriptor;var w=(n,s,r,g)=>{for(var m=g>1?void 0:g?K(s,r):s,e=n.length-1,o;e>=0;e--)(o=n[e])&&(m=(g?o(s,r,m):o(m))||m);return g&&m&&J(s,r,m),m};import{mover as ve}from"/openarm_srf.js";import{t as A,tr as R}from"/i18n.js";import{Scene3d as ue}from"/scene3d.js";import{ArmWays as he,GHOST as be,NO_WAY as B}from"/openarm_srf.js";import{elementDefine as te,onConnectedAfter as oe,onConnectedBody as ie}from"/swc.js";import{say as ne,t as T}from"/i18n.js";import{setLevel as N}from"/plugins/util.js";import{elementDefine as U,onConnectedBody as q}from"/swc.js";import{t as k}from"/i18n.js";var O=["still","raise","lower"],ee=4e3,H=n=>{let s="openarm-calibration-guide";if(n.customElements.get(s))return s;let r=class extends n.HTMLElement{constructor(){super(...arguments);this.doneAt=-1/0}render(){return`
        <style>
          openarm-calibration-guide { display: block; margin-top: 10px; padding: 10px 12px; border: 1px solid #ffb36b; border-radius: 8px; }
          openarm-calibration-guide:not([data-step]) { display: none; }
          openarm-calibration-guide svg { display: block; width: 100%; }
          openarm-calibration-guide .label { font-size: 13px; line-height: 18px; font-weight: 600; color: #cfd9e6; white-space: nowrap; }
          openarm-calibration-guide .screen { color: #35c5ff; }
          openarm-calibration-guide .lift { visibility: hidden; }
          openarm-calibration-guide[data-step=raise] .corner { visibility: hidden; }
          openarm-calibration-guide[data-step=raise] .lift { visibility: visible; }
          openarm-calibration-guide .forearm { transform-origin: 30px 112px; }
          openarm-calibration-guide[data-step=raise] .forearm { animation: openarm-raise 1.6s ease-in-out infinite; }
          openarm-calibration-guide[data-step=lower] .forearm { animation: openarm-raise 1.6s ease-in-out infinite reverse; }
          @keyframes openarm-raise { 0%, 15% { transform: rotate(0deg); } 75%, 100% { transform: rotate(-32deg); } }
          @media (prefers-reduced-motion: reduce) { openarm-calibration-guide .forearm { animation: none !important; } openarm-calibration-guide[data-step=raise] .forearm { transform: rotate(-32deg); } }
          openarm-calibration-guide .now { word-break: keep-all; margin-top: 8px; font-size: 19px; line-height: 1.35; font-weight: 700; color: #ffb36b; }
          openarm-calibration-guide .now b { color: #8fa3bd; font-size: 14px; }
          openarm-calibration-guide .now > :not([aria-current]) { display: none; }
          openarm-calibration-guide { position: relative; }
          openarm-calibration-guide .left { position: absolute; top: 8px; right: 14px; font-size: 40px; line-height: 1; color: #ffb36b; font-variant-numeric: tabular-nums; }
          openarm-calibration-guide .done { display: none; color: #54d18c; font-size: 19px; font-weight: 700; }
          openarm-calibration-guide[data-step=done] { border-color: #54d18c; }
          openarm-calibration-guide[data-step=done] :is(svg, .now) { display: none; }
          openarm-calibration-guide[data-step=done] .done { display: block; }
        </style>
        <svg viewBox="0 -34 290 184" aria-hidden="true">
          <path class="lift" d="M268 112A238 238 0 0 0 243 9" fill="none" stroke="#ffb36b" stroke-width="2.5" stroke-dasharray="5 4"/><path class="lift" d="M236 14L238 -1L250 7Z" fill="#ffb36b"/>
          <foreignObject x="6" y="131" width="64" height="20"><div class="label ">${k("teleop.guide_elbow")}</div></foreignObject><foreignObject x="154" y="131" width="130" height="20"><div class="label " style="text-align: right">${k("teleop.guide_front")} →</div></foreignObject>
          <path d="M30 108V-14" stroke="#335c8c" stroke-width="28" stroke-linecap="round"/><path class="corner" d="M46 78H62V94" fill="none" stroke="#cfd9e6" stroke-width="2"/>
          <g class="forearm">
            <path d="M30 112L128 106" stroke="#3f6ea5" stroke-width="28" stroke-linecap="round"/>
            <path d="M126 92Q150 86 176 92Q194 96 200 106L196 111L130 118Z" fill="#e8b48c"/>
            <rect x="136" y="112" width="86" height="11" rx="4" fill="#d5dde8"/><rect x="141" y="110.500" width="76" height="4" fill="#35c5ff"/>
            <g fill="#e8b48c" stroke="#a9744f" stroke-width="1"><rect x="150" y="106" width="11" height="22" rx="5.500"/><rect x="163" y="106" width="11" height="22" rx="5.500"/><rect x="176" y="107" width="11" height="21" rx="5.500"/></g>
            <foreignObject x="226" y="111" width="64" height="20"><div class="label phone">${k("teleop.guide_phone")}</div></foreignObject>
            <path d="M210 110L214 92" stroke="#35c5ff" stroke-width="1.200"/><foreignObject x="203" y="72" width="64" height="20"><div class="label screen">${k("teleop.guide_screen")}</div></foreignObject>
          </g>
        </svg>
        <div class="now" role="status">${O.map((e,o)=>`<div data-is="${e}"><b>${o+1}/${O.length}</b> ${k(`teleop.step_${e}`)}</div>`).join("")}</div>
        <b class="left" aria-hidden="true"></b>
        <div class="done" role="status">${k("teleop.step_done")}</div>
      `}show(e,o){let l=this.dataset.step,d=performance.now();e==="done"&&l&&l!=="done"&&(this.doneAt=d),e==="-"||e==="done"&&d-this.doneAt>ee?delete this.dataset.step:this.dataset.step=e;let u=this.querySelector(".left");u&&(u.textContent=e==="still"&&o>0?String(Math.ceil(o)):""),this.querySelectorAll(".now > *").forEach(x=>x.toggleAttribute("aria-current",!1)),this.querySelector(`[data-is="${e}"]`)?.setAttribute("aria-current","step")}};return w([q],r.prototype,"render",1),r=w([U(s,{window:n})],r),s};var ae=1e3,re=100,se=180/Math.PI;function le({x:n,y:s,z:r,w:g}){return[Math.atan2(2*(g*n+s*r),1-2*(n*n+s*s)),Math.asin(Math.max(-1,Math.min(1,2*(g*s-r*n)))),Math.atan2(2*(g*r+n*s),1-2*(s*s+r*r))].map(m=>m*se)}var P=n=>{let s="openarm-phone-motion";if(n.customElements.get(s))return s;let r=class extends n.HTMLElement{constructor(){super(...arguments);this.phone="";this.arm="";this.attitude=n.document.createElement("srf-attitude");this.guide=n.document.createElement(H(n));this.count=0;this.at=0;this.countedAt=performance.now();this.drawnAt=0}render(){let e=(o,l)=>`<tr data-row="${o}"><th scope="row">${l}</th><td>-</td><td>-</td><td>-</td></tr>`;return`
        <style>
          openarm-phone-motion { display: block; padding: 14px 16px; overflow: auto; }
          openarm-phone-motion h3 { display: flex; flex-wrap: wrap; justify-content: space-between; gap: 2px 10px; margin: 0; font-size: 15px; }
          openarm-phone-motion .link { font-size: 13px; font-weight: 400; }
          openarm-phone-motion .stage { height: min(260px, 32vh); }
          openarm-phone-motion table { width: 100%; border-collapse: collapse; font-variant-numeric: tabular-nums; }
          openarm-phone-motion :is(th, td) { padding: 5px 2px; text-align: right; font-weight: 400; border-bottom: 1px solid #1d2733; }
          openarm-phone-motion th { color: #8fa3bd; }
          openarm-phone-motion th[scope=row] { text-align: left; }
          openarm-phone-motion .turned { font-variant-numeric: tabular-nums; }
        </style>
        <h3><span>${this.phone} → ${this.arm}</span><span class="link" role="status"></span></h3>
        <div class="stage"></div>
        <table>
          <tr><td></td><th scope="col">x</th><th scope="col">y</th><th scope="col">z</th></tr>
          ${e("orientation",T("teleop.orientation"))}${e("angular",T("teleop.angular"))}${e("linear",T("teleop.linear"))}
        </table>
        <p>${T("teleop.turned")} <b class="turned">-</b></p>
      `}fill(){this.attitude.box=[.5,1,.07];let e=this.querySelector(".stage");e.before(this.guide),e.append(this.attitude),this.tick()}imu(e){let o=performance.now();if(e?(this.at=o,++this.count):this.at=0,e&&o-this.drawnAt<re)return;this.drawnAt=o,this.attitude.set(e&&e.orientation);let l=(d,u,x)=>this.querySelectorAll(`[data-row=${d}] td`).forEach((S,L)=>{S.textContent=u?u[L].toFixed(x):"-"});l("orientation",e&&le(e.orientation),1),l("angular",e&&[e.angular.x,e.angular.y,e.angular.z],2),l("linear",e&&[e.linear.x,e.linear.y,e.linear.z],1)}turned(e){let o=this.querySelector(".turned");o&&ne(o,e==="-"?"-":`${e}°`)}calibration(e,o){this.guide.show(e,o)}tick(){let e=this.querySelector(".link");if(!e)return;let o=performance.now(),l=this.count/((o-this.countedAt)/1e3);this.count=0,this.countedAt=o,this.at&&o-this.at>ae&&this.imu(null),this.at?N(e,T("teleop.phone_on",l.toFixed(0)),"ok"):N(e,T("teleop.phone_off"),"bad")}};return w([ie],r.prototype,"render",1),w([oe],r.prototype,"fill",1),r=w([te(s,{window:n})],r),s};import{elementDefine as pe,eventClickDelegateLight as C,onConnectedAfter as de,onConnectedBody as ce}from"/swc.js";import{say as me,t as z}from"/i18n.js";import{setLevel as W}from"/plugins/util.js";var E=[{name:"sensitivity",label:z("teleop.sensitivity"),min:.2,max:2,step:.1,unit:"×"},{name:"max_speed",label:z("teleop.max_speed"),min:.1,max:.9,step:.05,unit:" rad/s"}],fe=["waiting","calibrating","blocked","slow"],G=n=>{let s="openarm-teleop";if(n.customElements.get(s))return s;let r=class extends n.HTMLElement{constructor(){super(...arguments);this.phones=[];this.on=null;this.busy=!1;this.failed=null;this.said=null;this.held=null}render(){return`
        <style>
          openarm-teleop { display: flex; flex-direction: column; height: 100%; }
          openarm-teleop .bar { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 12px; padding: 12px 16px; border-bottom: 1px solid #1d2733; }
          openarm-teleop .bar > div { flex: 1; min-width: 14em; }
          openarm-teleop .state { font-size: 16px; }
          openarm-teleop .problem { color: #ffb36b; overflow-wrap: anywhere; }
          openarm-teleop .problem:empty { display: none; }
          openarm-teleop .bar button { padding: 10px 20px; font-weight: 600; }
          openarm-teleop .start:not(:disabled) { background: #1f6f4a; border-color: #54d18c; }
          openarm-teleop label { display: grid; grid-template-columns: auto auto; justify-content: space-between; gap: 2px 10px; width: 170px; }
          openarm-teleop label input { grid-column: 1 / -1; width: 100%; margin: 0; }
          openarm-teleop label output { font-variant-numeric: tabular-nums; }
          openarm-teleop .main { flex: 1; min-height: 0; display: grid; grid-template-columns: minmax(260px, 330px) 1fr minmax(260px, 330px); }
          openarm-teleop .arms { min-width: 0; min-height: 0; border: solid #1d2733; border-width: 0 1px; }
          @media (max-width: 1000px) {
            openarm-teleop { height: auto; min-height: 100%; }
            openarm-teleop .main { grid-template-columns: 1fr; }
            openarm-teleop .arms { order: -1; height: 55vh; border-width: 0 0 1px; }
          }
        </style>
        <div class="bar">
          <div><b class="state" role="status"></b><div class="problem" role="alert"></div></div>
          ${E.map(({name:e,label:o,min:l,max:d,step:u})=>`<label><span>${o}</span><output></output><input type="range" name="${e}" min="${l}" max="${d}" step="${u}" disabled></label>`).join("")}
          <button type="button" class="start">${z("teleop.start")}</button>
          <button type="button" class="stop danger">${z("teleop.stop")}</button>
        </div>
        <div class="main"><div class="arms"></div></div>
      `}fill(){let[e,...o]=this.phones,l=this.querySelector(".arms");l.append(this.arms),l.before(e),l.after(...o);for(let{name:d}of E){let u=this.slider(d);u.addEventListener("input",()=>this.write(d)),u.addEventListener("change",async()=>{this.held=d;let x=await this.set(d,Number(u.value));this.failed?.by!=="stop"&&this.fail("set",x),this.held=null})}this.show(null,"")}show(e,o,l){this.on=e,e!==null&&(this.said!==null&&this.said!==e&&this.failed?.by!=="stop"&&(this.failed=null),this.said=e);let d=this.querySelector(".state");d&&(W(d,z(e===null?"teleop.unknown":e?l?.calibrating.length?"teleop.learning":"teleop.on":"teleop.off"),e===null?"bad":e&&!l?.calibrating.length?"ok":""),this.failed?this.problem(this.failed.problem):e?this.problem(z(u=>fe.flatMap(x=>(l?.[x]??[]).map(S=>u(`teleop.${x}`,u(S)))).join("  "))):o&&this.problem(o),this.querySelector(".start").disabled=this.busy||e!==!1)}slider(e){return this.querySelector(`[name=${e}]`)}write(e){let o=this.slider(e),{unit:l}=E.find(({name:d})=>d===e);me(o.parentElement.querySelector("output"),o.disabled?"-":Number(o.value).toFixed(2)+l)}dial(e,o,l){let d=this.slider(e);!d||this.held===e||d.matches(":active")||(d.disabled=o===null,l&&(d.max=String(l)),o!==null&&(d.value=String(o)),this.write(e))}fail(e,o){this.failed=o?{by:e,problem:o}:null,this.problem(o)}problem(e){W(this.querySelector(".problem"),e,"")}async onStart(){if(this.busy||this.on!==!1)return;this.busy=!0,this.fail("start",""),this.show(this.on,"");let e=await this.start();this.busy=!1,this.failed?.by!=="stop"&&this.fail("start",e),this.show(this.on,"")}async onStop(){this.fail("stop",await this.stop())}};return w([ce],r.prototype,"render",1),w([de],r.prototype,"fill",1),w([C(".start")],r.prototype,"onStart",1),w([C(".stop")],r.prototype,"onStop",1),r=w([pe(s,{window:n})],r),s};var ge="iPhone arm teleop",we=3e3,F=500,I=24,xe={left:"#ffb347",right:"#4fc3f7"},ye=["#ff6b6b","#54d18c","#6aa9ff"];function Y(n,s,r){let g=n.addView({id:"iphone_imu_arm_teleop",title:A("teleop.title")}),m=document.createElement(G(window)),e=new ue({yaw:-1.57,pitch:1.2,distance:1.45,tx:0,ty:0,tz:.42});e.lookOnly();let o=new he(e,n),l=new Map,d=new Map,u=new Map,x=i=>i.startsWith("left")?"left":"right",S=new Map(Object.entries(s.options).map(([i,p])=>{let t=document.createElement(P(window));return t.phone=i,t.arm=A(p.startsWith("left")?"openarm-srf.arms.left":"openarm-srf.arms.right"),n.onTopic(`${i}/target_pose`,({pose:f})=>l.set(x(p),{pose:f,at:performance.now()})),n.onTopic(`${i}/target_joint_states`,({names:f,positions:c})=>d.set(x(p),{joints:new Map(f.map((M,$)=>[M,c[$]])),at:performance.now()})),n.onTopic(`${i}/imu/data`,f=>t.imu(f)),[i,t]})),L=i=>i.then(({error:p})=>p??"",p=>p.message);m.phones=[...S.values()],m.arms=e.canvas,m.start=async()=>{let i=await L(n.rpc("teleop/start"));return i&&A("teleop.not_started",i)},m.stop=async()=>{let i=await L(n.rpc("teleop/stop"));return i&&A("teleop.not_stopped",i)},m.set=async(i,p)=>{let{results:t}=await n.setParameters("iphone_imu_arm_teleop",{[i]:p}).catch(f=>({results:[{successful:!1,reason:f.message}]}));return t?.[0]?.successful?"":A("teleop.not_set",t?.[0]?.reason??"")},g.panel.append(m);let j=-1/0;n.onTopic("diagnostics",i=>{let p=i.status.find(({name:a})=>a===ge);if(!p)return;j=performance.now();let t=a=>p.values.find(v=>v.key===a)?.value??"-",f=p.message.indexOf(": "),c=a=>[...S].filter(([v])=>a(v)).map(([,{arm:v}])=>v),M=c(a=>t(`${a}/waiting`)==="true"),$=a=>!["","-"].includes(t(`${a}/blocked`)),_=c($),h=c(a=>t(`${a}/slow`)==="true"&&!$(a)),b=a=>t(`${a}/waiting`)==="true"?"-":t(`${a}/calibration`),y=c(a=>!["-","done"].includes(b(a)));m.show(t("state")==="active",f<0?"":p.message.slice(f+2),{waiting:M,calibrating:y,blocked:_,slow:h});for(let{name:a}of E)m.dial(a,t(a)==="-"?null:Number(t(a)),Number(t(`${a}_limit`))||void 0);for(let[a,v]of Object.entries(s.options))u.set(x(v),t(`${a}/unreachable`)==="-"?"":t(`${a}/unreachable`));for(let[a,v]of S)v.turned(t(`${a}/turned`)),v.calibration(b(a),Number(t(`${a}/calibration_left`))||0)});let V=()=>{j=-1/0,m.show(null,"");for(let{name:i}of E)m.dial(i,null);for(let i of S.values())i.turned("-"),i.calibration("-",0)};setInterval(()=>{for(let i of S.values())i.tick();performance.now()-j>we&&V()},1e3),window.addEventListener("app-reference",()=>{V();for(let i of S.values())i.imu(null)});let Q=(i,{position:p,orientation:t},f)=>{let{context:c}=e,M=!!u.get(i),$=M?`rgb(${B})`:xe[i],_=[p.x,p.y,p.z],h=e.project(_);if(!h)return;let b=[[1-2*(t.y*t.y+t.z*t.z),2*(t.x*t.y+t.w*t.z),2*(t.x*t.z-t.w*t.y)],[2*(t.x*t.y-t.w*t.z),1-2*(t.x*t.x+t.z*t.z),2*(t.y*t.z+t.w*t.x)],[2*(t.x*t.z+t.w*t.y),2*(t.y*t.z-t.w*t.x),1-2*(t.x*t.x+t.y*t.y)]];c.setLineDash([5,4]),e.line([e.project(f),h],$,2),c.setLineDash([]),b.forEach((y,a)=>e.line([h,e.project(y.map((v,X)=>_[X]+.09*v))],ye[a],3)),c.fillStyle=$,c.beginPath(),c.arc(h.x,h.y,8,0,2*Math.PI),c.fill(),c.font="600 13px system-ui, sans-serif",c.fillText(R(M?"teleop.goal_no_way":"teleop.goal",R(`openarm-srf.arms.${i}`),Math.round(100*Math.hypot(..._.map((y,a)=>y-f[a])))),h.x+14,h.y-12)},Z=(i,p,t)=>{let f=n.latest("joint_states");if(!f)return;let c=new Map(f.names.map((h,b)=>[h,f.positions[b]])),M=Math.max(...[...p].map(([h,b])=>Math.abs(b-(c.get(h)??b))));if(M<.03)return;let $=h=>n.urdfTransforms(new Map([...c,...[...p].map(([b,y])=>{let a=c.get(b)??y;return[b,a+Math.max(-M*h,Math.min(M*h,y-a))]})])),_=u.get(i)?B:be;o.ghost(p,t,_),e.line(Array.from({length:I+1},(h,b)=>{let y=$(b/I).get(`openarm_${i}_hand_tcp`);return e.project([y[0][3],y[1][3],y[2][3]])}),`rgb(${_})`,3)},D=()=>{if(requestAnimationFrame(D),!e.begin())return;e.parts(n.urdfVisuals());let i=n.urdfTransforms();if(o.mover=r(),i&&o.draw(i),i)for(let[p,{joints:t,at:f}]of d)performance.now()-f<F&&Z(p,t,i);for(let[p,{pose:t,at:f}]of l){let c=i?.get(`openarm_${p}_hand_tcp`);c&&performance.now()-f<F&&Q(p,t,[c[0][3],c[1][3],c[2][3]])}};requestAnimationFrame(D)}var Ye={iphone_imu_arm_teleop(n,s){Y(n,s,()=>ve)}};export{Ye as plugins};
