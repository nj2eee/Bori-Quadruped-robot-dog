// Blender triangle mesh: little-endian vertex count, 12-byte packed vertices, uint32 indices.
(async function robotView(){
 const canvas=document.querySelector('#dog'),tip=document.querySelector('#orbitTip');
 const gl=canvas.getContext('webgl2',{alpha:true,antialias:true,preserveDrawingBuffer:true});
 try{
  if(!gl)throw Error('WebGL 2 unavailable');
  const response=await fetch('bori.mesh');
  if(!response.ok)throw Error('Model unavailable');
  const bytes=await response.arrayBuffer();
  const n=new DataView(bytes).getUint32(0,true),start=4+n*12;
  if(!n||start>=bytes.byteLength||(bytes.byteLength-start)%12)throw Error('Invalid mesh');
  // Sample the mesh for projected bounds so the robot stays framed as it turns.
  const vertices=new Int16Array(bytes,4,n*6);
  const samples=[];
  for(let i=0;i<vertices.length;i+=6*19)
   samples.push(vertices[i]/32767,vertices[i+1]/32767,vertices[i+2]/32767);
  let program;
  function shader(type,code){
   const sh=gl.createShader(type);gl.shaderSource(sh,code);gl.compileShader(sh);
   if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(sh));
   gl.attachShader(program,sh);gl.deleteShader(sh);
  }
  function init(){
   program=gl.createProgram();
   shader(gl.VERTEX_SHADER,`#version 300 es
    layout(location=0) in vec3 position;
    layout(location=1) in vec3 normal;
    layout(location=2) in vec3 color;
    uniform mat3 camera;
    uniform vec2 scale, center;
    out vec3 N;
    out vec3 C;
    void main(){
     vec3 p=camera*position;
     float w=1.-p.z*.135;
     gl_Position=vec4((p.xy-center*w)*scale,-p.z*.35,w);
     N=camera*normal; C=color;
    }`);
   shader(gl.FRAGMENT_SHADER,`#version 300 es
    precision highp float;
    in vec3 N;in vec3 C;out vec4 pixel;
    void main(){
     vec3 n=normalize(N);
     vec3 light=normalize(vec3(-.55,.8,.75));
     float key=max(0.,dot(n,light));
     float sky=max(0.,n.y);
     float rim=pow(max(0.,dot(n,normalize(vec3(.4,.8,-.4)))),4.);
     float highlight=pow(max(0.,dot(n,normalize(light+vec3(0,0,1)))),32.);
     vec3 rgb=C*(.62+.42*key+.14*sky)+vec3(.7,.82,1.)*(.25*rim+.06*sky)+.24*highlight;
     if(C.b>.95&&C.g>.9)rgb=C;
     pixel=vec4(rgb,1.);
    }`);
   gl.linkProgram(program);
   if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
   gl.useProgram(program);
   gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer());
   gl.bufferData(gl.ARRAY_BUFFER,new Uint8Array(bytes,4,n*12),gl.STATIC_DRAW);
   [gl.SHORT,gl.BYTE,gl.UNSIGNED_BYTE].forEach((type,i)=>{
    gl.enableVertexAttribArray(i);gl.vertexAttribPointer(i,3,type,true,12,[0,6,9][i]);
   });
   gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,gl.createBuffer());
   gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,new Uint32Array(bytes,start),gl.STATIC_DRAW);
   gl.enable(gl.DEPTH_TEST);
  }
  let yaw=.86,pitch=.28,frame=0,pointer=null;
  function render(){
   frame=0;
   if(!canvas.clientWidth||!canvas.clientHeight||gl.isContextLost())return;
   const ratio=Math.min(devicePixelRatio,2);
   canvas.width=Math.round(canvas.clientWidth*ratio);canvas.height=Math.round(canvas.clientHeight*ratio);
   gl.viewport(0,0,canvas.width,canvas.height);
   gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
   const c=Math.cos(yaw),s=Math.sin(yaw),u=Math.cos(pitch),v=Math.sin(pitch);
   let left=Infinity,right=-Infinity,top=-Infinity,bottom=Infinity;
   for(let i=0;i<samples.length;i+=3){
    const x=samples[i],y=samples[i+1],z=samples[i+2],f=c*x+s*y;
    const w=1-.135*(u*f+v*z),px=(c*y-s*x)/w,py=(u*z-v*f)/w;
    left=Math.min(left,px);right=Math.max(right,px);
    top=Math.max(top,py);bottom=Math.min(bottom,py);
   }
   const aspect=canvas.width/canvas.height;
   const zoom=Math.min(1.82/(top-bottom),1.86*aspect/(right-left));
   gl.uniform2f(gl.getUniformLocation(program,'center'),(right+left)/2,(top+bottom)/2);
   gl.uniformMatrix3fv(gl.getUniformLocation(program,'camera'),false,[-s,-c*v,c*u,c,-s*v,s*u,0,u,v]);
   gl.uniform2f(gl.getUniformLocation(program,'scale'),zoom/aspect,zoom);
   gl.drawElements(gl.TRIANGLES,(bytes.byteLength-start)/4,gl.UNSIGNED_INT,0);
   canvas.dataset.ready='true';
  }
  function redraw(){if(!frame)frame=requestAnimationFrame(render)}
  canvas.onpointerdown=e=>{
   if(pointer!==null||document.querySelector('.pad.active'))return;
   pointer=e.pointerId;canvas.setPointerCapture(pointer);
   canvas.onpointermove=m=>{
    if(m.pointerId!==pointer)return;
    yaw-=(m.clientX-e.clientX)*.014;pitch=Math.max(-.45,Math.min(1.12,pitch+(m.clientY-e.clientY)*.011));
    e=m;redraw();
   };
  };
  canvas.onlostpointercapture=()=>{pointer=null;canvas.onpointermove=null};
  canvas.ondblclick=()=>{yaw=.86;pitch=.28;redraw()};
  canvas.onwebglcontextlost=e=>e.preventDefault();
  canvas.onwebglcontextrestored=()=>{init();redraw()};
  init();new ResizeObserver(redraw).observe(canvas);redraw();
  tip.textContent='Drag to rotate';
 }catch(error){tip.textContent='3D view unavailable';console.warn(error)}
})();
