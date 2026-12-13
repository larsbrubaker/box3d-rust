#include <box3d/box3d.h>
#include <stdio.h>
// Build against the pinned C library, redirect stdout to the matching fixture.
// With an argument, record after creating a joint and a touching sphere pair.
int main(int argc, char **argv) {
  (void)argv;
  int populated = argc > 1;
  b3WorldDef wd = b3DefaultWorldDef();
  b3WorldId w = b3CreateWorld(&wd);
  b3Recording *r = b3CreateRecording(0);
  if (!populated)
    b3World_StartRecording(w, r);
  b3BodyDef bd = b3DefaultBodyDef();
  b3BodyId a = b3CreateBody(w, &bd);
  bd.type = b3_dynamicBody;
  bd.position.y = 3;
  bd.fixedRotation = true;
  b3BodyId b = b3CreateBody(w, &bd);
  b3ShapeDef sd = b3DefaultShapeDef();
  b3Sphere s = {{0, 0, 0}, 0.5f};
  b3CreateSphereShape(b, &sd, &s);
  b3Body_SetFixedRotation(b, false);
  b3RevoluteJointDef jd = b3DefaultRevoluteJointDef();
  jd.base.bodyIdA = a;
  jd.base.bodyIdB = b;
  jd.maxSpringTorque = 7;
  b3CreateRevoluteJoint(w, &jd);
  if (populated) {
    bd.position.x = 5;
    bd.position.y = 0.95f;
    b3BodyId c = b3CreateBody(w, &bd);
    b3CreateSphereShape(c, &sd, &s);
    s.center.x = 5;
    b3CreateSphereShape(a, &sd, &s);
    b3World_Step(w, 1.f / 60, 4);
    b3World_StartRecording(w, r);
  }
  for (int i = 0; i < 5; ++i)
    b3World_Step(w, 1.f / 60, 4);
  b3World_StopRecording(w);
  fwrite(b3Recording_GetData(r), 1, b3Recording_GetSize(r), stdout);
  b3DestroyRecording(r);
  b3DestroyWorld(w);
}
