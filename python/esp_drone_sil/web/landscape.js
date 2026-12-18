import * as T from 'three';

export function landscape(scene) {
  const ground = new T.Group();
  scene.add(ground);
  // Fixed seed keeps the airfield identical between replays.
  let seed = 984;
  function random() {
    seed = seed * 16807 % 2147483647;
    return seed / 2147483647;
  }
  scene.background = new T.Color(0xcce4f1);
  scene.fog = new T.FogExp2(0xc9dfe9, .00083);
  scene.add(new T.HemisphereLight(0xfffcf4,0xa1adba,1.88));
  const sun = new T.DirectionalLight(0xfff0d7,2.1);
  sun.position.set(-5,9,-3);
  scene.add(sun);
  const sky = new T.Mesh(new T.SphereGeometry(3800,48,32),new T.ShaderMaterial({
    side:T.BackSide, depthWrite:false,
    vertexShader:`varying float h;
      void main(){ h=normalize(position).y;
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.); }`,
    fragmentShader:`varying float h;
      void main(){ gl_FragColor=vec4(mix(vec3(.84,.92,.97),vec3(.09,.4,.82),smoothstep(-.05,.42,h)),1.);
        #include <colorspace_fragment>
      }`
  }));
  scene.add(sky);

  // Batch flat-coloured terrain and scenery into a single draw call.
  const positions=[], colors=[];
  function triangle(a,b,c,color) {
    positions.push(...a,...b,...c);
    const rgb = new T.Color(color).toArray();
    colors.push(...rgb,...rgb,...rgb);
  }
  function quad(a,b,c,d,color) {
    triangle(a,b,c,color);
    triangle(a,c,d,color);
  }
  function rectangle(x,z,w,d,y,color) {
    quad([x-w/2,y,z-d/2],[x+w/2,y,z-d/2],[x+w/2,y,z+d/2],[x-w/2,y,z+d/2],color);
  }
  rectangle(0,0,5000,5000,-.08,0x829e68);
  const fields = [0x93af65,0xaec072,0xb7bd79,0x819f61,0x76975d,0xcac482,0x9fb858,0x8ea96c];
  for (let x=-1200;x<1200;x+=120) {
    for (let z=-1200;z<1200;z+=90) {
      const color = fields[Math.floor(random()*fields.length)];
      rectangle(x,z,118,88,0,color);
      if (random()<.45) {
        const stripe = new T.Color(color).multiplyScalar(.93);
        for (let k=-40;k<44;k+=8) rectangle(x,z+k,117,4,.02,stripe);
      }
    }
  }
  // Winding river west of the runway.
  const river = z => -285+75*Math.sin(z*.009)+50*Math.cos(z*.004);
  for (let z=-1400;z<1400;z+=20) {
    for (const [w,h,color] of [[37,.09,0xbec49b],[33,.12,0x4c9dad]]) {
      const a=river(z), b=river(z+20);
      quad([a-w,h,z],[a+w,h,z],[b+w,h,z+20],[b-w,h,z+20],color);
    }
  }
  // Faceted ridges beyond the flat flight area.
  let last;
  for (let ring=0;ring<7;ring++) {
    const row=[];
    for (let i=0;i<96;i++) {
      const angle=i*Math.PI/48, radius=840+ring*194+random()*135;
      const h=ring===0 ? -1 : ring*(24+random()*29+14*Math.cos(angle*7));
      row.push([radius*Math.sin(angle),h,radius*Math.cos(angle)]);
    }
    if (last) {
      for (let i=0;i<96;i++) {
        const j=(i+1)%96;
        const shade=()=>new T.Color(ring<3 ? 0x4f8068 : 0x58788b).multiplyScalar(.65+random()*.65);
        triangle(last[i],last[j],row[i],shade());
        triangle(row[i],last[j],row[j],shade());
      }
    }
    last=row;
  }
  for (let group=0;group<195;group++) {
    const cx=random()*1550-775, cz=random()*1550-775;
    for (let n=0;n<27;n++) {
      const x=cx+random()*65, z=cz+random()*58;
      if (Math.abs(x-river(z))<37 || Math.abs(x)<55 || (Math.abs(x)<85 && Math.abs(z)<240)) continue;
      const h=5+random()*9, r=h*.26;
      rectangle(x+r,z+r*.5,r*3.4,r*1.6,.06,0x5c804e);
      const crown = new T.Color(0x235c41).multiplyScalar(.6+random()*.9);
      for (let i=0;i<5;i++) {
        const edge = k => [x+r*Math.cos(k*1.257),.2,z+r*Math.sin(k*1.257)];
        triangle(edge(i),edge(i+1),[x,h,z],crown.clone().multiplyScalar(.6+i*.18));
      }
    }
  }
  const runwayStart = positions.length;
  rectangle(0,0,96,460,.1,0x9da96d);
  rectangle(0,0,23,400,.14,0x4d565c);
  for (let z=-180;z<=180;z+=18) rectangle(0,z,.55,9,.18,0xf5f2df);
  for (const side of [-1,1]) {
    rectangle(side*10.8,0,.4,398,.18,0xf5f2df);
    for (let i=-4;i<=4;i++) rectangle(i*2,side*191,1,9,.18,0xf5f2df);
  }
  const runwayEnd = positions.length;
  rectangle(44,0,65,123,.14,0x909897);
  for (const z of [-40,0,40]) {
    for (const [w,y,color] of [[26,4,0xb9c0bd],[28,8,0x607688]]) {
      const box = new T.Mesh(new T.BoxGeometry(w,y===4?8:1,31),new T.MeshStandardMaterial({color}));
      box.position.set(55,y,z);
      ground.add(box);
    }
    quad([41.9,0,z-12],[41.9,6,z-12],[41.9,6,z+12],[41.9,0,z+12],0x384957);
  }
  function surface(vertices,paint) {
    const geo=new T.BufferGeometry();
    geo.setAttribute('position',new T.Float32BufferAttribute(vertices,3));
    geo.setAttribute('color',new T.Float32BufferAttribute(paint,3));
    const mesh=new T.Mesh(geo,new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide}));
    ground.add(mesh);
    return mesh;
  }
  const runway = surface(positions.splice(runwayStart,runwayEnd-runwayStart),
                         colors.splice(runwayStart,runwayEnd-runwayStart));
  surface(positions,colors);
  function align(flight) {
    const angle = flight.phases ? flight.settings.heading*Math.PI/180 : 0;
    const length = flight.phases ? Math.hypot(flight.series.truePn.at(-1), flight.series.truePe.at(-1)) : 0;
    // Centre a straight test strip on the recorded flight and keep its width fixed.
    ground.rotation.y = -angle;
    ground.position.set(Math.sin(angle)*length/2,0,-Math.cos(angle)*length/2);
    ground.scale.z = Math.max(1,(length+200)/1450);
    runway.scale.z = Math.max(1,(length+100)/400)/ground.scale.z;
  }
  return {sky,align};
}
