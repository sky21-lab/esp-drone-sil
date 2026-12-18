import * as T from 'three';

// Aircraft axes at zero attitude: forward -Z, starboard +X, up +Y.
export function makeAircraft() {
  const plane = new T.Group();
  const paint = color => new T.MeshStandardMaterial({color, roughness: 0.53, side: T.DoubleSide});
  const white = paint(0xf6f7ee), orange = paint(0xff5115), dark = paint(0x182637);
  const glass = paint(0x20415a);
  glass.roughness = 0.18;
  function part(geometry, material, x=0, y=0, z=0, parent=plane) {
    const mesh = new T.Mesh(geometry, material);
    mesh.position.set(x,y,z);
    parent.add(mesh);
    return mesh;
  }
  // Loft the fuselage through elliptical sections along the centreline.
  const body = new T.LatheGeometry([
    [0,-.52],[.044,-.49],[.065,-.39],[.076,-.26],[.074,-.1],[.06,.08],
    [.036,.27],[.018,.49],[.014,.57],[0,.6]
  ].map(([r,z]) => new T.Vector2(r,z)), 32);
  body.rotateX(Math.PI/2);
  part(body, white).scale.x = .86;
  const ball = new T.SphereGeometry(1,32,16);
  part(ball,glass,0,.052,-.238).scale.set(.057,.061,.16);
  part(ball,dark,0,.035,-.23).scale.set(.064,.046,.183);
  part(ball,orange,0,0,-.486).scale.set(.044,.045,.06);
  const propeller = part(new T.BoxGeometry(.016,.32,.005),dark,0,0,-.527);
  const disk = part(new T.CircleGeometry(.16,48),new T.MeshBasicMaterial({
    color:0xb8cdda,transparent:true,opacity:.18,side:T.DoubleSide,depthWrite:false
  }),0,0,-.527);

  // Each pair of sections defines a tapered panel with a curved leading edge.
  function panel(mat, a, b) {
    const points = [], indices = [];
    const profile = [[0,0],[.06,.034],[.3,.064],[1,.012],[1,-.015],[.3,-.041],[.06,-.023]];
    for (const [x,y,z,chord] of [a,b]) {
      for (const [u,h] of profile) points.push(x,y+h*chord,z+u*chord);
    }
    const n = profile.length;
    for (let i=0;i<n;i++) {
      const j = (i+1)%n;
      indices.push(i,j,i+n,j,j+n,i+n);
    }
    for (let i=1;i<n-1;i++) indices.push(0,i+1,i,n,n+i,n+i+1);
    const geometry = new T.BufferGeometry();
    geometry.setAttribute('position',new T.Float32BufferAttribute(points,3));
    geometry.setIndex(indices);
    geometry.computeVertexNormals();
    return part(geometry,mat);
  }

  const ailerons = [];
  for (const side of [-1,1]) {
    const section = x => [side*x,.039+x*.063,-.143+x*.09,.207-x*.09];
    for (const [start,end,mat] of [[0,.5,white],[.5,.524,dark],[.524,.547,white],
                                    [.547,.65,orange],[.65,.69,white],[.69,.75,orange]]) {
      panel(mat,section(start),section(end));
    }
    panel(white,[0,.039,.064,.05],[side*.25,.055,.064,.05]);
    const hinge = part(new T.BoxGeometry(.488,.009,.048).translate(0,0,.024),
                       white,side*.5,.071,.066);
    hinge.rotation.z = side*.063;
    ailerons.push(hinge);
    panel(white,[0,.014,.373,.134],[side*.242,.02,.432,.075]);
    panel(orange,[side*.242,.02,.432,.075],[side*.28,.02,.455,.052]);
  }
  const elevator = part(new T.BoxGeometry(.54,.009,.043).translate(0,0,.0215),orange,0,.017,.508);
  const fin = panel(orange,[0,0,.351,.195],[.17,0,.487,.059]);
  fin.rotation.z = Math.PI/2;
  const rudder = part(new T.BoxGeometry(.009,.151,.044).translate(0,0,.022),dark,0,.083,.548);

  const gear = new T.Group();
  plane.add(gear);
  for (const [x,z] of [[-.125,.065],[.125,.065],[0,-.34]]) {
    part(new T.CylinderGeometry(.006,.006,.155,8),dark,x,-.095,z,gear);
    part(new T.CylinderGeometry(.04,.04,.026,20),dark,x,-.17,z,gear).rotation.z = Math.PI/2;
  }
  part(new T.BoxGeometry(.265,.016,.018),dark,0,-.03,.065,gear);

  function animate(frame, limits, gearScale) {
    gear.visible = !!gearScale;
    const offset = gear.visible ? .15 + .21*gearScale : 0;
    plane.position.set(frame.truePe,-frame.truePd+offset,-frame.truePn);
    const rad = Math.PI/180;
    plane.rotation.set(frame.truePitchDeg*rad,-frame.trueYawDeg*rad,-frame.trueRollDeg*rad,'YXZ');
    ailerons[0].rotation.x = frame.actAileron*limits[0];
    ailerons[1].rotation.x = -frame.actAileron*limits[0];
    elevator.rotation.x = -frame.actElevator*limits[1];
    rudder.rotation.y = frame.actRudder*limits[2];
    propeller.rotation.z = frame.timeSec*48;
    disk.visible = frame.actThrottle > .01;
    propeller.visible = !disk.visible;
  }
  return {plane, animate};
}
