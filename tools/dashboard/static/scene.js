import * as T from 'three';
import {OrbitControls} from '/vendor/OrbitControls.js';
const V=a=>new T.Vector3(...a), up=V([0,0,1]), yAxis=V([0,1,0]);
const C={left:0x63c9b4,right:0x8baaf2,cup:0xf5a46a,die:0xd8a2e7,goal:0xffdb68,zone:0xa5cc79,rejected:0xe77b77,feasible:0x58c4d5,selected:0x8ee879,entry:0x9ba3ff,x:0xfc826e,y:0x9ad47e,z:0x77adff};
export function createScene(parent){
  const world=new T.Scene();world.background=new T.Color(0x19251f);
  const renderer=new T.WebGLRenderer({antialias:true,alpha:false});renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  parent.prepend(renderer.domElement);
  const camera=new T.PerspectiveCamera(37,1,.012,150);camera.up.copy(up);
  const controls=new OrbitControls(camera,renderer.domElement);controls.minDistance=.12;controls.maxDistance=60;
  controls.enableDamping=true;controls.dampingFactor=.13;controls.maxPolarAngle=Math.PI-.015;
  world.add(new T.HemisphereLight(0xf0faf4,0x768783,1.85));
  const key=new T.DirectionalLight(0xfff4de,2.3);key.position.set(.9,-.7,2);world.add(key);
  const rim=new T.DirectionalLight(0xb4d9ff,1.5);rim.position.set(-1,1,.5);world.add(rim);
  const grid=new T.GridHelper(2.4,24,0x788778,0x3b4c41);grid.rotation.x=Math.PI/2;world.add(grid);
  const dynamic=new T.Group();world.add(dynamic);
  const geom={tube:new T.CylinderGeometry(1,1,1,14), ball:new T.SphereGeometry(1,18,12),box:new T.BoxGeometry(1,1,1),
    cone:new T.ConeGeometry(1,1,12),cup:new T.CylinderGeometry(1,.78,1,32,1,true),rim:new T.TorusGeometry(1,.066,8,44)};
  const meshes=new Map(),materials=new Map(),labels=new Map();
  function mat(color,alpha=1){const k=color+'-'+alpha;if(!materials.has(k))materials.set(k,new T.MeshStandardMaterial({color,roughness:.68,metalness:.10,side:T.DoubleSide,transparent:alpha<1,opacity:alpha,depthWrite:alpha>=1}));return materials.get(k)}
  function mesh(id,type,color,alpha=1){if(!meshes.has(id)){const o=new T.Mesh(geom[type],mat(color,alpha));dynamic.add(o);meshes.set(id,o)}const o=meshes.get(id);o.material=mat(color,alpha);o.visible=true;return o}
  function line(id,a,b,r,color,type='tube',depth=null,normal=null){const d=b.clone().sub(a),length=d.length();if(length<1e-6)return;d.normalize();
    const o=mesh(id,type,color);o.position.copy(a).lerp(b,.5);
    if(type==='box'){const cross=new T.Vector3().crossVectors(normal||up,d);if(cross.lengthSq()<1e-7)cross.crossVectors(yAxis,d);cross.normalize();
      o.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(d,cross,new T.Vector3().crossVectors(d,cross)));o.scale.set(length,r,depth||r)}
    else{o.quaternion.setFromUnitVectors(yAxis,d);o.scale.set(r,length,r)}}
  function ball(id,p,r,color){const o=mesh(id,'ball',color);o.position.copy(p);o.scale.setScalar(r)}
  function arrow(id,a,dir,len,color,rad=.0019){const d=dir.clone().normalize(),b=a.clone().addScaledVector(d,len),c=b.clone().addScaledVector(d,-len*.21);line(id,a,c,rad,color);line(id+'head',c,b,rad*2.7,color,'cone')}
  function label(id,text,p,fg='#e4ece4'){if(!labels.has(id)){const can=document.createElement('canvas');can.width=256;can.height=56;const ctx=can.getContext('2d');
    ctx.font='600 27px sans-serif';const width=Math.ceil(ctx.measureText(text).width)+20;can.width=width;ctx.font='600 27px sans-serif';
    ctx.fillStyle='rgba(16,27,22,.84)';ctx.fillRect(0,2,width,50);ctx.fillStyle=fg;ctx.textBaseline='middle';ctx.fillText(text,10,27);
    const tex=new T.CanvasTexture(can);tex.colorSpace=T.SRGBColorSpace;const sprite=new T.Sprite(new T.SpriteMaterial({map:tex,depthTest:false,transparent:true}));
    sprite.renderOrder=5;sprite.scale.set(.039*width/56,.039,1);dynamic.add(sprite);labels.set(id,sprite)}
    const s=labels.get(id);s.visible=true;s.position.copy(p)}
  function axes(id,p,m,L){for(const [i,k] of ['x','y','z'].entries())arrow(id+k,p,V(m.map(row=>row[i]).slice(0,3)),L,C[k])}
  function arm(side,a){const color=C[side],chain=a.chain.map(V),palm=V(a.palm),tcp=V(a.tcp.slice(0,3).map(r=>r[3])),n=V(a.tcp.slice(0,3).map(r=>r[2]));
    for(let i=0;i<chain.length;i++){if(i)line(side+i,chain[i-1],chain[i],i<4?.021:.016,0xa0aca4);ball(side+'j'+i,chain[i],i===0?.041:(i<4?.027:.020),color)}
    line(side+'collar',chain.at(-1),palm,.022,color);const pivots=a.jaws.map(j=>V(j[0]));
    line(side+'bar',pivots[0],pivots[1],.02,color,'box',.025,n);const hub=pivots[0].clone().lerp(pivots[1],.5);
    line(side+'motor',palm,hub,.04,color,'box',.038,n);
    a.jaws.forEach((j,i)=>{const root=V(j[0]),tip=V(j[1]),mid=root.clone().lerp(tip,.68);
      line(side+'finger'+i,root,mid,.018,color,'box',.022,n);line(side+'pad'+i,mid,tip,.013,0xe0e7dc,'box',.021,n);ball(side+'pivot'+i,root,.013,0x535d55)});
    axes(side+'tcp',tcp,a.tcp,.075);ball(side+'center',tcp,.0045,0xffffff);label(side,side==='left'?'L · 左臂':'R · 右臂',chain[0].clone().addScaledVector(up,.048))}
  let points=[],preset='iso';
  const views={iso:V([1.18,-1.35,.98]),top:V([.001,0,1.6]),front:V([1.65,0,.001])};
  function fit(which=preset){preset=which;const box=new T.Box3().setFromPoints(points.length?points:[V([0,-.32,-.14]),V([.5,.32,.12])]);
    const center=box.getCenter(new T.Vector3()),sphere=box.getBoundingSphere(new T.Sphere());
    const fov=T.MathUtils.degToRad(camera.fov)/2;
    const distance=Math.max(.43,sphere.radius)*1.19/Math.sin(Math.min(fov,Math.atan(Math.tan(fov)*camera.aspect)));
    controls.target.copy(center);camera.position.copy(center).addScaledVector(views[which].clone().normalize(),distance);
    camera.far=Math.max(150,distance*3);camera.updateProjectionMatrix();camera.lookAt(center);controls.update()}
  let first=true;
  function update(s){for(const o of meshes.values())o.visible=false;for(const o of labels.values())o.visible=false;
    const origin=V([0,0,0]);points=[origin];ball('origin',origin,.009,0xe3eadf);
    for(const [axis,vec] of Object.entries({x:[1,0,0],y:[0,1,0],z:[0,0,1]})){arrow('base'+axis,origin,V(vec),.155,C[axis],.0026);label('axis'+axis,axis.toUpperCase(),V(vec).multiplyScalar(.176))}
    Object.entries(s.arms).forEach(([side,a])=>{arm(side,a);points.push(...a.chain.map(V),...a.jaws.map(j=>V(j[1])))});
    for(const [id,obj] of Object.entries(s.objects)){const p=V(obj.point);points.push(p);const faded=s.now-obj.stamp>30,alpha=faded?.47:.88;
      if(id==='cup' && obj.axis){const d=V(obj.axis).normalize(),o=mesh('cup','cup',C.cup,alpha);o.material=mat(C.cup,alpha);o.position.copy(p);o.scale.set(.035,.093,.035);o.quaternion.setFromUnitVectors(yAxis,d);
        const mouth=p.clone().addScaledVector(d,.0465),edge=mesh('mouth','rim',C.cup);edge.scale.setScalar(.035);edge.position.copy(mouth);edge.quaternion.setFromUnitVectors(up,d);arrow('opening',mouth,d,.05,C.cup)}
      else if(id==='die'){const o=mesh('die','box',C.die,alpha);o.material=mat(C.die,alpha);o.scale.setScalar(.015);o.position.copy(p)}
      else ball('cupdot',p,.012,C.cup);
      if(obj.matrix){const ref=V(obj.matrix.slice(0,3).map(r=>r[3]));axes("objectAxes"+id,ref,obj.matrix,.043);points.push(ref)}
      label(id,id==='cup'?'骰盅':'白骰',p.clone().add(V([0,0,.06])),id==='cup'?'#ffc798':'#ebc8ff')}
    s.targets.forEach((t,i)=>{if(t.ghost && t.tip==='entry')return;const p=V(t.point||t.matrix.slice(0,3).map(r=>r[3]));points.push(p);
      const color=C[t.role]??C.goal, m=t.matrix, id='target'+i;
      if(m){
        const x=V(m.slice(0,3).map(r=>r[0])), y=V(m.slice(0,3).map(r=>r[1]));
        const palm=p.clone().addScaledVector(x,-.055);
        arrow(id+'heading',palm,x,.05,color,t.ghost?.0012:.0025);
        if(!t.ghost){
          const jaw=palm.clone().addScaledVector(y,.016), other=palm.clone().addScaledVector(y,-.016);
          line(id+'palm',jaw,other,.0025,color);
          for(const [k,start] of [jaw,other].entries())line(id+'jaw'+k,start,start.clone().addScaledVector(x,.035),.0025,color);
          axes(id+'axes',p,m,.028);
        }
      }
      if(t.ghost)return;
      const ring=mesh(id+'ring','rim',color);ring.position.copy(p);ring.scale.setScalar(.013);
      if(m)ring.quaternion.setFromRotationMatrix(new T.Matrix4().set(...m.flat()));else ring.quaternion.identity();
      const names={requested:'请求点',planned:'规划终点',entry:'进近位姿',selected:'选定位姿',feasible:'可行候选',rejected:'未通过候选'};
      const title=(names[t.role]||'目标')+(t.tip==='entry'?' · 进近':t.tip==='closing'?' · 闭爪':'');
      label(id+title,title,p.clone().add(V([0,0,t.tip==='entry'||t.role==='entry'?.078:.027])));
    });
    if(s.zone){const z=s.zone,p=V([z.x,z.y,z.z]).multiplyScalar(.001),l=z.length*.0005,w=z.width*.0005;
      const v=[[-l,-w],[l,-w],[l,w],[-l,w]].map(([x,y])=>p.clone().add(V([x,y,0])));points.push(...v);
      const plate=mesh('zone','box',C.zone,.22);plate.position.copy(p);plate.scale.set(2*l,2*w,.0015);
      for(let i=0;i<4;i++)line('zone'+i,v[i],v[(i+1)%4],.002,C.zone);label('zone','结算区',v[2].clone().addScaledVector(up,.02),'#d3f7bc')}
    if(first && Object.keys(s.arms).length){first=false;fit()}}
  function resize(){const w=parent.clientWidth,h=parent.clientHeight;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix()}
  new ResizeObserver(resize).observe(parent);resize();fit();
  renderer.setAnimationLoop(()=>{controls.update();renderer.render(world,camera)});
  return {update,fit,focus(a){const p=V(a.tcp.slice(0,3).map(r=>r[3]));controls.target.copy(p);
    const m=a.tcp;camera.position.copy(p).addScaledVector(V(m.slice(0,3).map(r=>r[0])),.09)
    .addScaledVector(V(m.slice(0,3).map(r=>r[1])),.34).addScaledVector(V(m.slice(0,3).map(r=>r[2])),.22);
    controls.update()},zoom(k){camera.position.sub(controls.target).multiplyScalar(k).add(controls.target);controls.update()}};
}
