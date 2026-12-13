struct Camera {
    vp: mat4x4f, sun: mat4x4f, eye: vec4f, options: vec4f
}
@group(0) @binding(0) var<uniform> camera: Camera;
@group(0) @binding(1) var depth: texture_depth_2d;
@group(0) @binding(2) var comparison: sampler_comparison;

struct Input {
    @location(0) local: vec3f, @location(1) normal: vec3f,
    @location(2) center: vec4f, @location(3) rotation: vec4f,
    @location(4) halfsize: vec4f, @location(5) color: vec4f
}
struct Surface {
    @builtin(position) clip: vec4f, @location(0) p: vec3f,
    @location(1) n: vec3f, @location(2) color: vec4f
}
fn rotate(q:vec4f,v:vec3f)->vec3f {
    return v+2.*cross(q.xyz,cross(q.xyz,v)+q.w*v);
}
fn position(i:Input)->vec3f {
    let s=i.halfsize.xyz;
    var p=i.local;
    if i.center.w==0. {
        let bevel=min(s.x,min(s.y,s.z))*.065;
        p=i.local*(s-bevel)+bevel*i.normal;
    } else if i.center.w<3. {
        p=i.local*s.y+s.x*i.normal;
    }
    return rotate(i.rotation,p)+i.center.xyz;
}
@vertex fn shadow(i:Input)->@builtin(position) vec4f {
    // A hidden bed must neither occlude the view nor cast a shadow.
    if i.halfsize.w < 0. {return vec4f(0.,0.,-1.,1.);}
    if camera.options.w>.5 && i.center.w==4. {return vec4f(0.,0.,-1.,1.);}
    return camera.sun*vec4f(position(i),1.);
}
@vertex fn scene(i:Input)->Surface {
    if i.halfsize.w < 0. {return Surface(vec4f(0.,0.,-1.,1.),vec3f(0.),vec3f(0.),vec4f(0.));}
    let p=position(i);
    // Open the near half of the inward-facing benchmark shells.
    if camera.options.w>.5 && i.center.w==4. && dot(i.normal,camera.eye.xyz-p)<0. {
        return Surface(vec4f(0.,0.,-1.,1.),vec3f(0.),vec3f(0.),vec4f(0.));
    }
    return Surface(camera.vp*vec4f(p,1.),p,rotate(i.rotation,i.normal),vec4f(i.color.rgb,i.halfsize.w));
}
fn grid(p:vec2f)->f32 {
    let width=max(fwidth(p),vec2f(.0001));
    let line=abs(fract(p+.5)-.5)/width;
    return (1.-smoothstep(.15,1.,min(line.x,line.y)))*(1.-smoothstep(.1,.6,max(width.x,width.y)));
}
@fragment fn shade(s:Surface)->@location(0) vec4f {
    let n=normalize(s.n);
    let v=normalize(camera.eye.xyz-s.p);
    let l=normalize(vec3f(-.55,1.,.38));
    let light=camera.sun*vec4f(s.p,1.);
    let uv=light.xy*vec2f(.5,-.5)+.5;
    var lit=0.;
    for(var x=-1;x<=1;x++){
        for(var y=-1;y<=1;y++){
            lit+=textureSampleCompareLevel(depth,comparison,uv+vec2f(f32(x),f32(y))/2048.,light.z-.00042)/9.;
        }
    }
    if any(abs(light.xy)>vec2f(.998)) || light.z<0. || light.z>1. {lit=1.;}
    let key=max(dot(n,l),0.)*lit;
    let rim=pow(1.-max(dot(n,v),0.),3.);
    let spec=pow(max(dot(normalize(v+l),n),0.),48.)*lit;
    let fill=max(dot(n,normalize(vec3f(1.,.5,-.7))),0.);
    var color=s.color.rgb*(.52+.16*n.y+.48*key+vec3f(.08,.16,.28)*fill)
        +vec3f(.55,.79,1.)*(rim*.32+spec*.54);
    // Soft studio bounce keeps down-facing surfaces readable from below.
    color+=s.color.rgb*max(-n.y,0.)*.33;
    let lines=(.042*grid(s.p.xz)+.052*grid(s.p.xz/5.))*camera.options.x;
    let bright=camera.options.z>.5;
    let sky=select(vec3f(.115,.156,.225),vec3f(.90,.93,.97),bright);
    if bright {color=color*1.13+vec3f(.018,.025,.042);}
    if s.color.a>.5 && n.y>.9 {
        let night=(vec3f(.15,.196,.265)+lines)*(.48+.58*lit);
        let day=(vec3f(.83,.87,.92)-lines*1.45)*mix(vec3f(.61,.68,.78),vec3f(1.),lit);
        color=select(night,day,bright);
    }
    let fog=smoothstep(1.08,2.2,distance(camera.eye.xyz,s.p)/camera.eye.w);
    color=mix(color,sky,fog);
    if camera.options.y>.5 {color=pow(color,vec3f(2.2));}
    return vec4f(color,1.);
}
