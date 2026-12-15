//-----------------------------------------------------------------------------
// Headless multi-view & geometric verification harness for Chamfer & Fillet.
// Renders 6 panels per scenario via SolveSpace's native CairoPixmapRenderer
// and emits a machine-readable score.json for VLM & automated hill-climbing.
//-----------------------------------------------------------------------------
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
#include <sys/stat.h>

#include "solvespace.h"
#include "platform/platform.h"

using namespace SolveSpace;

namespace SolveSpace {
namespace Platform {
    extern std::vector<Platform::Path> fontFiles;
}
}

//-----------------------------------------------------------------------------
// Filesystem helpers
//-----------------------------------------------------------------------------
static void MkdirP(const std::string &path) {
    std::string cur;
    for(size_t i = 0; i < path.size(); i++) {
        cur.push_back(path[i]);
        if(path[i] == '/' && cur.size() > 1) {
            mkdir(cur.c_str(), 0755);
        }
    }
    mkdir(path.c_str(), 0755);
}

//-----------------------------------------------------------------------------
// Geometry creation helpers (mirroring test/group/chamfer/helpers.h)
//-----------------------------------------------------------------------------
static hGroup CreateBoxExtrude(double w = 20.0, double d = 20.0, double h = 20.0) {
    hGroup sketchGroupH = SS.GW.activeGroup;
    hEntity workplaneH  = SS.GW.ActiveWorkplane();

    hRequest rh[4];
    for(int i = 0; i < 4; i++) {
        Request r = {};
        r.type = Request::Type::LINE_SEGMENT;
        r.group = sketchGroupH;
        r.workplane = workplaneH;
        r.construction = false;
        SK.request.AddAndAssignId(&r);
        rh[i] = r.h;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    Vector corners[4] = {
        { 0, 0, 0 },
        { w, 0, 0 },
        { w, d, 0 },
        { 0, d, 0 },
    };
    for(int i = 0; i < 4; i++) {
        SK.GetEntity(rh[i].entity(1))->PointForceTo(corners[i]);
        SK.GetEntity(rh[i].entity(2))->PointForceTo(corners[(i + 1) % 4]);
    }
    for(int i = 0; i < 4; i++) {
        Constraint c = {};
        c.type = Constraint::Type::POINTS_COINCIDENT;
        c.group = sketchGroupH;
        c.workplane = workplaneH;
        c.ptA = rh[i].entity(2);
        c.ptB = rh[(i + 1) % 4].entity(1);
        SK.constraint.AddAndAssignId(&c);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    Group eg = {};
    eg.type = Group::Type::EXTRUDE;
    eg.opA = sketchGroupH;
    eg.predef.entityB = workplaneH;
    eg.subtype = Group::Subtype::ONE_SIDED;
    eg.valA = h;
    eg.name = "extrude";
    eg.visible = true;
    eg.color = RGBi(130, 145, 165);
    eg.scale = 1;
    eg.order = SK.group.n + 1;
    SK.group.AddAndAssignId(&eg);
    SK.groupOrder.Add(&eg.h);
    SS.GW.activeGroup = eg.h;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    // Force exact extrusion height h along +Z (ONE_SIDED doubles translate)
    Group *egp = SK.GetGroup(eg.h);
    egp->ExtrusionForceVectorTo({ 0, 0, h * 0.5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return eg.h;
}

static hGroup CreatePolygonExtrude(const std::vector<Vector> &pts, double h = 20.0) {
    hGroup sketchGroupH = SS.GW.activeGroup;
    hEntity workplaneH  = SS.GW.ActiveWorkplane();
    int n = (int)pts.size();
    std::vector<hRequest> rh(n);
    for(int i = 0; i < n; i++) {
        Request r = {};
        r.type = Request::Type::LINE_SEGMENT;
        r.group = sketchGroupH;
        r.workplane = workplaneH;
        r.construction = false;
        SK.request.AddAndAssignId(&r);
        rh[i] = r.h;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    for(int i = 0; i < n; i++) {
        SK.GetEntity(rh[i].entity(1))->PointForceTo(pts[i]);
        SK.GetEntity(rh[i].entity(2))->PointForceTo(pts[(i + 1) % n]);
    }
    for(int i = 0; i < n; i++) {
        Constraint c = {};
        c.type = Constraint::Type::POINTS_COINCIDENT;
        c.group = sketchGroupH;
        c.workplane = workplaneH;
        c.ptA = rh[i].entity(2);
        c.ptB = rh[(i + 1) % n].entity(1);
        SK.constraint.AddAndAssignId(&c);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    Group eg = {};
    eg.type = Group::Type::EXTRUDE;
    eg.opA = sketchGroupH;
    eg.predef.entityB = workplaneH;
    eg.subtype = Group::Subtype::ONE_SIDED;
    eg.valA = h;
    eg.name = "extrude";
    eg.visible = true;
    eg.color = RGBi(130, 145, 165);
    eg.scale = 1;
    eg.order = SK.group.n + 1;
    SK.group.AddAndAssignId(&eg);
    SK.groupOrder.Add(&eg.h);
    SS.GW.activeGroup = eg.h;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(eg.h)->ExtrusionForceVectorTo({ 0, 0, h * 0.5 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return eg.h;
}

enum FaceSpec { FS_FRONT, FS_BACK, FS_LEFT, FS_RIGHT, FS_TOP, FS_BOTTOM };

static hEntity FindBoxFaceByCoord(hGroup extrudeH, int axis, double targetVal) {
    Group *eg = SK.GetGroup(extrudeH);
    SShell *sh = &eg->runningShell;
    hEntity best = {};
    double bestErr = 1e30;
    for(SSurface &ss : sh->surface) {
        if(ss.face == 0) continue;
        Vector c = ss.PointAt(0.5, 0.5);
        double v = (axis == 0) ? c.x : (axis == 1 ? c.y : c.z);
        double err = fabs(v - targetVal);
        // Also check normal is aligned with axis
        Vector n = ss.NormalAt(0.5, 0.5).WithMagnitude(1.0);
        double align = fabs((axis == 0) ? n.x : (axis == 1 ? n.y : n.z));
        if(align > 0.9 && err < bestErr) {
            bestErr = err;
            best.v = ss.face;
        }
    }
    return best;
}

static hEntity GetBoxFace(hGroup extrudeH, FaceSpec spec) {
    switch(spec) {
        case FS_FRONT:  return FindBoxFaceByCoord(extrudeH, 1,  0.0);
        case FS_BACK:   return FindBoxFaceByCoord(extrudeH, 1, 20.0);
        case FS_LEFT:   return FindBoxFaceByCoord(extrudeH, 0,  0.0);
        case FS_RIGHT:  return FindBoxFaceByCoord(extrudeH, 0, 20.0);
        case FS_TOP:    return FindBoxFaceByCoord(extrudeH, 2, 20.0);
        case FS_BOTTOM: return FindBoxFaceByCoord(extrudeH, 2,  0.0);
    }
    return {};
}

static hEntity FindEdgeBetweenFaces(hGroup extrudeGroupH, hEntity face1, hEntity face2) {
    Group *eg = SK.GetGroup(extrudeGroupH);
    SShell *shell = &eg->runningShell;
    for(int i = 0; i < SK.entity.n; i++) {
        Entity &e = SK.entity.Get(i);
        if(e.group != extrudeGroupH) continue;
        if(e.type != Entity::Type::LINE_SEGMENT) continue;
        Vector v1 = e.EndpointStart();
        Vector v2 = e.EndpointFinish();
        for(SCurve &sc : shell->curve) {
            if(sc.pts.n < 2) continue;
            Vector first = sc.pts[0].p;
            Vector last  = sc.pts[sc.pts.n - 1].p;
            bool match = (first.Equals(v1) && last.Equals(v2)) ||
                         (first.Equals(v2) && last.Equals(v1));
            if(!match) continue;
            SSurface *sA = shell->surface.FindById(sc.surfA);
            SSurface *sB = shell->surface.FindById(sc.surfB);
            if((sA->face == face1.v && sB->face == face2.v) ||
               (sA->face == face2.v && sB->face == face1.v)) {
                return e.h;
            }
        }
    }
    return {};
}

static hEntity FindEdgeNearPoints(hGroup grpH, Vector pA, Vector pB) {
    for(int i = 0; i < SK.entity.n; i++) {
        Entity &e = SK.entity.Get(i);
        if(e.group != grpH) continue;
        if(e.type != Entity::Type::LINE_SEGMENT) continue;
        Vector v1 = e.EndpointStart();
        Vector v2 = e.EndpointFinish();
        if((v1.Equals(pA) && v2.Equals(pB)) || (v1.Equals(pB) && v2.Equals(pA))) {
            return e.h;
        }
    }
    return {};
}

static hGroup AddOpByEdge(hGroup prevGroup, hEntity edgeEntity, bool isChamfer, double val,
                          RgbaColor col = RGBi(170, 185, 200)) {
    if(edgeEntity.v == 0) {
        fprintf(stderr, "         WARN: edgeEntity is 0!\n");
        return {};
    }
    Group g = {};
    g.type = isChamfer ? Group::Type::CHAMFER : Group::Type::FILLET;
    g.opA = prevGroup;
    g.predef.entityB = edgeEntity;
    g.valA = val;
    g.meshCombine = Group::CombineAs::ASSEMBLE;
    g.name = isChamfer ? "chamfer" : "fillet";
    g.visible = true;
    g.color = col;
    g.scale = 1;
    g.order = SK.group.n + 1;
    SK.group.AddAndAssignId(&g);
    SK.groupOrder.Add(&g.h);
    SS.GW.activeGroup = g.h;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return g.h;
}

static hGroup CreateBoxWithPocketCutout() {
    CreateBoxExtrude(20, 20, 20);
    hGroup sketchGroupH = { 2 };
    Group *baseWp = SK.GetGroup(sketchGroupH);

    Group wpg = {};
    wpg.type = Group::Type::DRAWING_WORKPLANE;
    wpg.subtype = Group::Subtype::WORKPLANE_BY_POINT_ORTHO;
    wpg.predef.origin = baseWp->predef.origin;
    wpg.predef.q = baseWp->predef.q;
    wpg.name = "cut-sketch";
    wpg.visible = true;
    wpg.color = RGBi(130, 145, 165);
    wpg.scale = 1;
    wpg.order = SK.group.n + 1;
    SK.group.AddAndAssignId(&wpg);
    SK.groupOrder.Add(&wpg.h);
    SS.GW.activeGroup = wpg.h;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    hEntity wp = SS.GW.ActiveWorkplane();
    hRequest crh[4];
    for(int i = 0; i < 4; i++) {
        Request r = {};
        r.type = Request::Type::LINE_SEGMENT;
        r.group = wpg.h;
        r.workplane = wp;
        SK.request.AddAndAssignId(&r);
        crh[i] = r.h;
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    Vector pts[4] = { {0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0} };
    for(int i = 0; i < 4; i++) {
        SK.GetEntity(crh[i].entity(1))->PointForceTo(pts[i]);
        SK.GetEntity(crh[i].entity(2))->PointForceTo(pts[(i + 1) % 4]);
    }
    for(int i = 0; i < 4; i++) {
        Constraint c = {};
        c.type = Constraint::Type::POINTS_COINCIDENT;
        c.group = wpg.h;
        c.workplane = wp;
        c.ptA = crh[i].entity(2);
        c.ptB = crh[(i + 1) % 4].entity(1);
        SK.constraint.AddAndAssignId(&c);
    }
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    Group eg = {};
    eg.type = Group::Type::EXTRUDE;
    eg.opA = wpg.h;
    eg.predef.entityB = wp;
    eg.subtype = Group::Subtype::ONE_SIDED;
    eg.meshCombine = Group::CombineAs::DIFFERENCE;
    eg.valA = 10.0;
    eg.name = "cut-extrude";
    eg.visible = true;
    eg.color = RGBi(130, 145, 165);
    eg.scale = 1;
    eg.order = SK.group.n + 1;
    SK.group.AddAndAssignId(&eg);
    SK.groupOrder.Add(&eg.h);
    SS.GW.activeGroup = eg.h;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(eg.h)->ExtrusionForceVectorTo({ 0, 0, 5.0 });
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    return eg.h;
}

//-----------------------------------------------------------------------------
// Camera + Rendering helpers
//-----------------------------------------------------------------------------
static Camera MakeCamera(Vector target, Vector eyeDir, double viewRadius,
                         int width = 600, int height = 600) {
    Vector e = eyeDir.WithMagnitude(1.0);
    Vector upHint = (fabs(e.z) < 0.95) ? Vector{ 0, 0, 1 } : Vector{ 0, 1, 0 };
    Vector right = upHint.Cross(e).WithMagnitude(1.0);
    Vector up    = e.Cross(right).WithMagnitude(1.0);

    Camera cam = {};
    cam.pixelRatio = 1;
    cam.gridFit    = true;
    cam.width      = width;
    cam.height     = height;
    cam.projRight  = right;
    cam.projUp     = up;
    cam.offset     = target.ScaledBy(-1.0);
    cam.scale      = (std::min(width, height) * 0.43) / std::max(viewRadius, 1e-3);
    return cam;
}

static void RenderNormalView(const Camera &cam, const std::string &pngPath) {
    SS.GW.projRight = cam.projRight;
    SS.GW.projUp    = cam.projUp;
    SS.GW.offset    = cam.offset;
    SS.GW.scale     = cam.scale;
    SS.GW.showShaded       = true;
    SS.GW.showEdges        = true;
    SS.GW.showOutlines     = true;
    SS.GW.showFacesDrawing = false;
    SS.GW.showWorkplanes   = false;
    SS.GW.showNormals      = false;
    SS.GW.showPoints       = true;

    CairoPixmapRenderer canvas;
    canvas.antialias = true;
    canvas.SetLighting(SS.GW.GetLighting());
    canvas.SetCamera(cam);
    canvas.Init();

    canvas.StartFrame();
    SS.GW.Draw(&canvas);
    canvas.FlushFrame();
    canvas.FinishFrame();
    canvas.ReadFrame()->WritePng(Platform::Path::From(pngPath), /*flip=*/true);
    canvas.Clear();
}

static void RenderDiagNormals(const Camera &cam, Group *g, Vector interiorCenter,
                              bool checkConvexBackface, const std::string &pngPath) {
    SMesh mOk = {}, mFlip = {}, mBack = {}, mFace0 = {}, mHidden = {};
    for(int i = 0; i < g->displayMesh.l.n; i++) {
        STriangle tr = g->displayMesh.l[i];
        Vector c = tr.a.Plus(tr.b).Plus(tr.c).ScaledBy(1.0 / 3.0);
        Vector en = tr.EffectiveNormal();
        bool back     = checkConvexBackface && (en.Dot(c.Minus(interiorCenter)) < -0.01);
        bool flipHack = (tr.flags & STriangle::FLAG_FLIP_DISPLAY_NORMAL) != 0;
        bool hidden   = (tr.flags & STriangle::FLAG_DISPLAY_HIDDEN) != 0;
        bool face0    = (tr.meta.face == 0);

        if(back)          mBack.AddTriangle(&tr);
        else if(face0)    mFace0.AddTriangle(&tr);
        else if(hidden)   mHidden.AddTriangle(&tr);
        else if(flipHack) mFlip.AddTriangle(&tr);
        else              mOk.AddTriangle(&tr);
    }

    CairoPixmapRenderer canvas;
    canvas.antialias = true;
    canvas.SetLighting(SS.GW.GetLighting());
    canvas.SetCamera(cam);
    canvas.Init();
    canvas.StartFrame();

    auto drawBucket = [&](SMesh &bm, RgbaColor col) {
        if(bm.l.n == 0) return;
        for(int i = 0; i < bm.l.n; i++) bm.l[i].meta.color = col;
        Canvas::Fill fill = {};
        fill.layer = Canvas::Layer::NORMAL;
        fill.color = col;
        Canvas::Fill fillBack = {};
        fillBack.layer = Canvas::Layer::NORMAL;
        fillBack.color = RGBi(255, 20, 20);
        canvas.DrawMesh(bm, canvas.GetFill(fill), canvas.GetFill(fillBack));
    };

    drawBucket(mOk,     RGBi(65, 175, 90));   // Green = clean outward
    drawBucket(mFlip,   RGBi(245, 200, 25));  // Yellow = flip normal hack
    drawBucket(mHidden, RGBi(40, 210, 220));  // Cyan = hidden triangle
    drawBucket(mFace0,  RGBi(225, 45, 225));  // Magenta = unassigned face
    drawBucket(mBack,   RGBi(235, 35, 35));   // Red = backfacing

    // Triangle wireframe on top so individual corner triangles stand out
    Canvas::Stroke st = {};
    st.layer = Canvas::Layer::NORMAL;
    st.zIndex = 2;
    st.color = RGBi(15, 20, 25);
    st.width = 0.8;
    st.unit = Canvas::Unit::PX;
    Canvas::hStroke hst = canvas.GetStroke(st);
    SEdgeList triEdges = {};
    for(const STriangle &t : g->displayMesh.l) {
        triEdges.AddEdge(t.a, t.b);
        triEdges.AddEdge(t.b, t.c);
        triEdges.AddEdge(t.c, t.a);
    }
    canvas.DrawEdges(triEdges, hst);
    triEdges.Clear();

    canvas.FlushFrame();
    canvas.FinishFrame();
    canvas.ReadFrame()->WritePng(Platform::Path::From(pngPath), /*flip=*/true);
    canvas.Clear();
    mOk.Clear(); mFlip.Clear(); mBack.Clear(); mFace0.Clear(); mHidden.Clear();
}

static void RenderDiagWireDefects(const Camera &cam, Group *g,
                                  const SEdgeList &defectEdges,
                                  const SEdgeList &originEdges,
                                  const std::string &pngPath) {
    SMesh dimMesh = {};
    for(int i = 0; i < g->displayRenderMesh.l.n; i++) {
        STriangle tr = g->displayRenderMesh.l[i];
        tr.meta.color = RGBi(75, 82, 92);
        dimMesh.AddTriangle(&tr);
    }

    CairoPixmapRenderer canvas;
    canvas.antialias = true;
    canvas.SetLighting(SS.GW.GetLighting());
    canvas.SetCamera(cam);
    canvas.Init();
    canvas.StartFrame();

    Canvas::Fill fill = {};
    fill.layer = Canvas::Layer::NORMAL;
    fill.color = RGBi(75, 82, 92);
    canvas.DrawMesh(dimMesh, canvas.GetFill(fill), {});

    // All mesh triangle edges in pale gray-blue
    Canvas::Stroke stTri = {};
    stTri.layer = Canvas::Layer::NORMAL;
    stTri.zIndex = 1;
    stTri.color = RGBi(140, 165, 190);
    stTri.width = 0.8;
    stTri.unit = Canvas::Unit::PX;
    SEdgeList allE = {};
    for(const STriangle &t : dimMesh.l) {
        allE.AddEdge(t.a, t.b);
        allE.AddEdge(t.b, t.c);
        allE.AddEdge(t.c, t.a);
    }
    canvas.DrawEdges(allE, canvas.GetStroke(stTri));
    allE.Clear();

    // Naked / self-intersecting edges in bright RED on FRONT layer
    if(defectEdges.l.n > 0) {
        Canvas::Stroke stBad = {};
        stBad.layer = Canvas::Layer::FRONT;
        stBad.zIndex = 5;
        stBad.color = RGBi(255, 30, 30);
        stBad.width = 3.5;
        stBad.unit = Canvas::Unit::PX;
        canvas.DrawEdges(defectEdges, canvas.GetStroke(stBad));
    }

    // Stray origin lines in bright ORANGE on FRONT layer
    if(originEdges.l.n > 0) {
        Canvas::Stroke stOrig = {};
        stOrig.layer = Canvas::Layer::FRONT;
        stOrig.zIndex = 6;
        stOrig.color = RGBi(255, 165, 0);
        stOrig.width = 3.0;
        stOrig.unit = Canvas::Unit::PX;
        canvas.DrawEdges(originEdges, canvas.GetStroke(stOrig));
    }

    canvas.FlushFrame();
    canvas.FinishFrame();
    canvas.ReadFrame()->WritePng(Platform::Path::From(pngPath), /*flip=*/true);
    canvas.Clear();
    dimMesh.Clear();
}

//-----------------------------------------------------------------------------
// Scenario definition & runner
//-----------------------------------------------------------------------------
struct ScenarioResult {
    std::string name;
    std::string desc;
    bool boolean_failed = false;
    int tris = 0;
    int naked_edges = 0;
    int self_inter = 0;
    int backfacing = 0;
    int flip_hack = 0;
    int hidden_tris = 0;
    int unassigned_face = 0;
    int origin_lines = 0;
    int corner_tri_hack = 0;
    int straight_fillet_cap = 0;
    double volume = 0.0;
    bool stl_ok = false;
    bool step_ok = false;
};

struct Scenario {
    std::string name;
    std::string desc;
    Vector focusPoint;
    double closeupRadius;
    Vector closeupDirA;
    Vector closeupDirB;
    Vector interiorCenter;
    bool isConvexSolid;
    std::function<hGroup()> build;
};

static ScenarioResult RunScenario(const Scenario &sc, const std::string &rawDir) {
    ScenarioResult res;
    res.name = sc.name;
    res.desc = sc.desc;

    SK.Clear();
    SS.Clear();
    SS.Init();

    hGroup lastH = sc.build();
    Group *g = (lastH.v != 0) ? SK.group.FindByIdNoOops(lastH) : nullptr;
    if(!g) {
        res.boolean_failed = true;
        return res;
    }

    res.boolean_failed = g->booleanFailed;
    g->GenerateDisplayItems();
    SMesh *m = &g->displayMesh;
    res.tris = m->l.n;

    // Collect naked / self-intersecting edges
    SEdgeList defectEdges = {};
    bool inters = false, leaks = false;
    if(m->l.n > 0) {
        SKdNode *root = SKdNode::From(m);
        root->MakeCertainEdgesInto(&defectEdges,
            EdgeKind::NAKED_OR_SELF_INTER, /*coplanarIsInter=*/true,
            &inters, &leaks);
        // Count separately
        SEdgeList elNaked = {}, elInter = {};
        bool dumI = false, dumL = false;
        root->MakeCertainEdgesInto(&elNaked, EdgeKind::NAKED_OR_SELF_INTER, false, &dumI, &dumL);
        res.naked_edges = leaks ? std::max(1, elNaked.l.n) : 0;
        res.self_inter  = inters ? std::max(1, defectEdges.l.n - (leaks ? elNaked.l.n : 0)) : 0;
        if(inters && res.self_inter == 0) res.self_inter = 1;
        elNaked.Clear();
        elInter.Clear();
        res.volume = m->CalculateVolume();
    }

    // Triangle-level quality checks
    for(int i = 0; i < m->l.n; i++) {
        const STriangle &tr = m->l[i];
        if(tr.flags & STriangle::FLAG_FLIP_DISPLAY_NORMAL) res.flip_hack++;
        if(tr.flags & STriangle::FLAG_DISPLAY_HIDDEN)      res.hidden_tris++;
        if(tr.meta.face == 0)                              res.unassigned_face++;
        if(sc.isConvexSolid) {
            Vector c = tr.a.Plus(tr.b).Plus(tr.c).ScaledBy(1.0 / 3.0);
            if(tr.EffectiveNormal().Dot(c.Minus(sc.interiorCenter)) < -0.01) {
                res.backfacing++;
            }
        }
    }

    // Check B-rep for linear corner-triangle hacks & straight-line fillet caps
    for(SSurface &ss : g->runningShell.surface) {
        if(ss.degm == 1 && ss.degn == 1 && ss.trim.n == 3) {
            bool allLinear = true;
            bool nearFocus = false;
            for(STrimBy &stb : ss.trim) {
                SCurve *c = g->runningShell.curve.FindByIdNoOops(stb.curve);
                if(c && c->isExact && c->exact.deg >= 2) allLinear = false;
                if(stb.start.Minus(sc.focusPoint).Magnitude() < sc.closeupRadius) nearFocus = true;
            }
            if(allLinear && nearFocus) res.corner_tri_hack++;
        }
        if(ss.degm >= 2 || ss.degn >= 2) {
            // Curved fillet surface: flag ONLY a 2-point straight chord endcap
            // (marched intersection curves have isExact=false with pts.n >= 4).
            for(STrimBy &stb : ss.trim) {
                SCurve *c = g->runningShell.curve.FindByIdNoOops(stb.curve);
                if(!c) continue;
                double len = stb.finish.Minus(stb.start).Magnitude();
                bool isFlatChord = (!c->isExact || c->exact.deg < 2) && (c->pts.n <= 2);
                if(len > LENGTH_EPS && len < 6.0 && isFlatChord) {
                    if(stb.start.Minus(sc.focusPoint).Magnitude() < sc.closeupRadius ||
                       stb.finish.Minus(sc.focusPoint).Magnitude() < sc.closeupRadius) {
                        res.straight_fillet_cap++;
                    }
                }
            }
        }
    }

    // Check stray visible origin lines (only flag non-base-extrude groups)
    SEdgeList originEdges = {};
    Vector origin = { 0, 0, 0 };
    for(int i = 0; i < SK.entity.n; i++) {
        Entity &e = SK.entity.Get(i);
        if(e.type != Entity::Type::LINE_SEGMENT || e.forceHidden) continue;
        Group *eg = SK.group.FindByIdNoOops(e.group);
        if(!eg || (eg->type != Group::Type::CHAMFER && eg->type != Group::Type::FILLET)) continue;
        Entity *p0 = SK.entity.FindByIdNoOops(e.point[0]);
        Entity *p1 = SK.entity.FindByIdNoOops(e.point[1]);
        if(!p0 || !p1) continue;
        Vector a = p0->PointGetNum(), b = p1->PointGetNum();
        if(a.Equals(origin) || b.Equals(origin)) {
            if(a.Minus(b).Magnitude() > 4.0) {
                res.origin_lines++;
                originEdges.AddEdge(a, b);
            }
        }
    }

    // Render 6 views
    std::string scDir = rawDir + "/" + sc.name;
    MkdirP(scDir);

    // Compute solid bounding box for overview framing
    Vector bmin = { 1e9, 1e9, 1e9 }, bmax = { -1e9, -1e9, -1e9 };
    if(m->l.n > 0) {
        for(const STriangle &t : m->l) {
            for(int k = 0; k < 3; k++) {
                bmin.x = std::min(bmin.x, t.vertices[k].x);
                bmin.y = std::min(bmin.y, t.vertices[k].y);
                bmin.z = std::min(bmin.z, t.vertices[k].z);
                bmax.x = std::max(bmax.x, t.vertices[k].x);
                bmax.y = std::max(bmax.y, t.vertices[k].y);
                bmax.z = std::max(bmax.z, t.vertices[k].z);
            }
        }
    } else {
        bmin = { 0, 0, 0 };
        bmax = { 20, 20, 20 };
    }
    Vector center = bmin.Plus(bmax).ScaledBy(0.5);
    double boxRad = bmax.Minus(bmin).Magnitude() * 0.55;

    // Auto-focus loaded .slvs fixtures tightly on the top chamfer/fillet junction
    Vector focus = sc.focusPoint;
    double zoomR = sc.closeupRadius;
    if(sc.name == "18_slvs_chaining") {
        // Center tightly on the top end where the horizontal fillet and vertical chamfers meet
        focus = { center.x, center.y, bmax.z - 2.0 };
        zoomR = 13.0;
    }

    Camera camIsoA  = MakeCamera(center, {  1.0, -1.2,  0.85 }, boxRad);
    Camera camIsoB  = MakeCamera(center, { -1.0,  1.2, -0.75 }, boxRad);
    Camera camZoomA = MakeCamera(focus,  sc.closeupDirA, zoomR);
    Camera camZoomB = MakeCamera(focus,  sc.closeupDirB, zoomR);

    RenderNormalView(camIsoA,  scDir + "/iso_a.png");
    RenderNormalView(camIsoB,  scDir + "/iso_b.png");
    RenderNormalView(camZoomA, scDir + "/closeup_a.png");
    RenderNormalView(camZoomB, scDir + "/closeup_b.png");
    RenderDiagNormals(camZoomA, g, sc.interiorCenter, sc.isConvexSolid, scDir + "/diag_norm.png");
    RenderDiagWireDefects(camZoomA, g, defectEdges, originEdges, scDir + "/diag_wire.png");

    // Verify STL & STEP export
    std::string stlPath  = scDir + "/out.stl";
    std::string stepPath = scDir + "/out.step";
    SS.exportChordTol = 0.25;
    SS.ExportMeshTo(Platform::Path::From(stlPath));
    StepFileWriter sfw = {};
    sfw.ExportSurfacesTo(Platform::Path::From(stepPath));
    struct stat stBuf;
    res.stl_ok  = (stat(stlPath.c_str(), &stBuf) == 0 && stBuf.st_size > 100);
    res.step_ok = (stat(stepPath.c_str(), &stBuf) == 0 && stBuf.st_size > 200);

    defectEdges.Clear();
    originEdges.Clear();
    return res;
}

static std::vector<Scenario> BuildScenarios(const std::string &repoRoot) {
    std::vector<Scenario> list;

    // 1. Single convex chamfer
    list.push_back({
        "01_single_chamfer", "Box vertical edge chamfer (d=3)",
        { 20, 0, 10 }, 11.0, { 1, -1.1, 0.7 }, { 0.4, -1.2, 0.9 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            return AddOpByEdge(b, e, true, 3.0);
        }
    });

    // 2. Single convex fillet
    list.push_back({
        "02_single_fillet", "Box vertical edge fillet (r=3)",
        { 20, 0, 10 }, 11.0, { 1, -1.1, 0.7 }, { 0.4, -1.2, 0.9 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            return AddOpByEdge(b, e, false, 3.0);
        }
    });

    // 3. Double CC (chamfer + chamfer) at top-front-right
    list.push_back({
        "03_double_cc_ftr", "CC at top-front-right (d=2.5, 2.5)",
        { 20, 0, 20 }, 7.0, { 1.0, -1.1, 0.9 }, { 0.3, -1.3, 0.5 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            hGroup g1 = AddOpByEdge(b, e1, true, 2.5);
            return AddOpByEdge(g1, e2, true, 2.5, RGBi(190, 165, 145));
        }
    });

    // 4. Double CF (non-fork) at top-front-right
    list.push_back({
        "04_double_cf_ftr", "CF (non-fork) at top-front-right (d=2.5, r=2.5)",
        { 20, 0, 20 }, 7.0, { 1.0, -1.1, 0.9 }, { 0.3, -1.3, 0.5 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            hGroup g1 = AddOpByEdge(b, e1, true, 2.5);
            return AddOpByEdge(g1, e2, false, 2.5, RGBi(190, 165, 145));
        }
    });

    // 5. Double CF (forkPattern!) at top-front-left
    list.push_back({
        "05_double_cf_ltf_fork", "CF (forkPattern) at left-top-front (d=2.5, r=2.5)",
        { 0, 0, 20 }, 7.0, { -1.0, -1.1, 0.9 }, { -1.3, -0.3, 0.5 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_TOP));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_FRONT));
            hGroup g1 = AddOpByEdge(b, e1, true, 2.5);
            return AddOpByEdge(g1, e2, false, 2.5, RGBi(190, 165, 145));
        }
    });

    // 6. Double FC at top-front-right
    list.push_back({
        "06_double_fc_ftr", "FC at top-front-right (r=2.5, d=2.5)",
        { 20, 0, 20 }, 7.0, { 1.0, -1.1, 0.9 }, { 0.3, -1.3, 0.5 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            hGroup g1 = AddOpByEdge(b, e1, false, 2.5);
            return AddOpByEdge(g1, e2, true, 2.5, RGBi(190, 165, 145));
        }
    });

    // 7. Double FF at top-front-right
    list.push_back({
        "07_double_ff_ftr", "FF at top-front-right (r=2.5, r=2.5)",
        { 20, 0, 20 }, 7.0, { 1.0, -1.1, 0.9 }, { 0.3, -1.3, 0.5 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            hGroup g1 = AddOpByEdge(b, e1, false, 2.5);
            return AddOpByEdge(g1, e2, false, 2.5, RGBi(190, 165, 145));
        }
    });

    // 8. Double CF asymmetric (chamfer 1.5, fillet 3.5)
    list.push_back({
        "08_double_cf_asym", "CF asymmetric at top-front-right (d=1.5, r=3.5)",
        { 20, 0, 20 }, 8.0, { 1.0, -1.1, 0.9 }, { 0.3, -1.3, 0.5 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            hGroup g1 = AddOpByEdge(b, e1, true, 1.5);
            return AddOpByEdge(g1, e2, false, 3.5, RGBi(190, 165, 145));
        }
    });

    // 9. Double FF asymmetric (fillet 1.5, fillet 3.5)
    list.push_back({
        "09_double_ff_asym", "FF asymmetric at top-front-right (r=1.5, r=3.5)",
        { 20, 0, 20 }, 8.0, { 1.0, -1.1, 0.9 }, { 0.3, -1.3, 0.5 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_RIGHT));
            hGroup g1 = AddOpByEdge(b, e1, false, 1.5);
            return AddOpByEdge(g1, e2, false, 3.5, RGBi(190, 165, 145));
        }
    });

    // 10. Triple CCC at corner (0, 0, 20)
    list.push_back({
        "10_triple_ccc", "3-corner CCC at left-front-top (d=2.5)",
        { 0, 0, 20 }, 7.0, { -1.0, -1.1, 0.9 }, { -0.4, -1.3, 0.6 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_FRONT));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_TOP));
            hEntity e3 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hGroup g1 = AddOpByEdge(b, e1, true, 2.5);
            hGroup g2 = AddOpByEdge(g1, e2, true, 2.5);
            return AddOpByEdge(g2, e3, true, 2.5);
        }
    });

    // 11. Triple FFF at corner (0, 0, 20)
    list.push_back({
        "11_triple_fff", "3-corner FFF at left-front-top (r=2.5)",
        { 0, 0, 20 }, 7.0, { -1.0, -1.1, 0.9 }, { -0.4, -1.3, 0.6 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_FRONT));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_TOP));
            hEntity e3 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hGroup g1 = AddOpByEdge(b, e1, false, 2.5);
            hGroup g2 = AddOpByEdge(g1, e2, false, 2.5);
            return AddOpByEdge(g2, e3, false, 2.5);
        }
    });

    // 12. Triple CCF at corner (0, 0, 20)
    list.push_back({
        "12_triple_ccf", "3-corner CCF at left-front-top (2.5)",
        { 0, 0, 20 }, 7.0, { -1.0, -1.1, 0.9 }, { -0.4, -1.3, 0.6 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity e1 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_FRONT));
            hEntity e2 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_LEFT), GetBoxFace(b, FS_TOP));
            hEntity e3 = FindEdgeBetweenFaces(b, GetBoxFace(b, FS_FRONT), GetBoxFace(b, FS_TOP));
            hGroup g1 = AddOpByEdge(b, e1, true, 2.5);
            hGroup g2 = AddOpByEdge(g1, e2, true, 2.5);
            return AddOpByEdge(g2, e3, false, 2.5);
        }
    });

    // 13. Chained 4 edges around top face (C-F-C-F)
    list.push_back({
        "13_chained_top_loop", "All 4 top edges (C-F-C-F, size=2.0)",
        { 10, 10, 20 }, 15.0, { 1.0, -1.1, 1.0 }, { -1.0, 1.1, 1.0 },
        { 10, 10, 10 }, true,
        []() {
            hGroup b = CreateBoxExtrude(20, 20, 20);
            hEntity top = GetBoxFace(b, FS_TOP);
            hEntity e1 = FindEdgeBetweenFaces(b, top, GetBoxFace(b, FS_FRONT));
            hEntity e2 = FindEdgeBetweenFaces(b, top, GetBoxFace(b, FS_RIGHT));
            hEntity e3 = FindEdgeBetweenFaces(b, top, GetBoxFace(b, FS_BACK));
            hEntity e4 = FindEdgeBetweenFaces(b, top, GetBoxFace(b, FS_LEFT));
            hGroup g1 = AddOpByEdge(b,  e1, true,  2.0);
            hGroup g2 = AddOpByEdge(g1, e2, false, 2.0);
            hGroup g3 = AddOpByEdge(g2, e3, true,  2.0);
            return AddOpByEdge(g3, e4, false, 2.0);
        }
    });

    // 14. Box with DIFFERENCE cutout + fillet on outer edge touching cutout
    list.push_back({
        "14_diff_cutout_fillet", "DIFF pocket box + fillet on top-right edge (r=2.0)",
        { 20, 0, 20 }, 10.0, { 1.0, -1.1, 0.9 }, { 0.4, -1.2, 0.6 },
        { 15, 15, 15 }, false,
        []() {
            hGroup cutH = CreateBoxWithPocketCutout();
            hEntity e = FindEdgeNearPoints({ 3 }, { 20, 0, 20 }, { 20, 20, 20 });
            if(e.v == 0) e = FindEdgeBetweenFaces({ 3 }, GetBoxFace({ 3 }, FS_TOP), GetBoxFace({ 3 }, FS_RIGHT));
            return AddOpByEdge(cutH, e, false, 2.0);
        }
    });

    // 15. Concave L-bracket interior edge fillet!
    list.push_back({
        "15_concave_fillet", "L-bracket interior concave edge fillet (r=2.5)",
        { 10, 10, 10 }, 11.0, { 1.0, 1.1, 0.8 }, { 0.5, 1.2, 0.5 },
        { 5, 5, 10 }, false,
        []() {
            std::vector<Vector> L = {
                {0, 0, 0}, {20, 0, 0}, {20, 10, 0}, {10, 10, 0}, {10, 20, 0}, {0, 20, 0}
            };
            hGroup b = CreatePolygonExtrude(L, 20.0);
            hEntity e = FindEdgeNearPoints(b, { 10, 10, 0 }, { 10, 10, 20 });
            return AddOpByEdge(b, e, false, 2.5);
        }
    });

    // 16. Concave L-bracket interior edge chamfer!
    list.push_back({
        "16_concave_chamfer", "L-bracket interior concave edge chamfer (d=2.5)",
        { 10, 10, 10 }, 11.0, { 1.0, 1.1, 0.8 }, { 0.5, 1.2, 0.5 },
        { 5, 5, 10 }, false,
        []() {
            std::vector<Vector> L = {
                {0, 0, 0}, {20, 0, 0}, {20, 10, 0}, {10, 10, 0}, {10, 20, 0}, {0, 20, 0}
            };
            hGroup b = CreatePolygonExtrude(L, 20.0);
            hEntity e = FindEdgeNearPoints(b, { 10, 10, 0 }, { 10, 10, 20 });
            return AddOpByEdge(b, e, true, 2.5);
        }
    });

    // 17. Angled (60°/120°) prism edge fillet + chamfer
    list.push_back({
        "17_angled_prism_fillet", "Hexagonal prism 120-deg edge fillet (r=2.5)",
        { 20, 10, 10 }, 11.0, { 1.2, -0.3, 0.7 }, { 0.9, 0.9, 0.7 },
        { 10, 10, 10 }, true,
        []() {
            std::vector<Vector> hex;
            for(int i = 0; i < 6; i++) {
                double ang = i * (2.0 * PI / 6.0);
                hex.push_back({ 10.0 + 10.0 * cos(ang), 10.0 + 10.0 * sin(ang), 0.0 });
            }
            hGroup b = CreatePolygonExtrude(hex, 20.0);
            hEntity e = FindEdgeNearPoints(b, { 20, 10, 0 }, { 20, 10, 20 });
            return AddOpByEdge(b, e, false, 2.5);
        }
    });

    // 18. Real .slvs chaining fixture
    list.push_back({
        "18_slvs_chaining", "Loaded chaining_test.slvs fixture",
        { 0, 0, 0 }, 25.0, { 1.0, -1.1, 0.8 }, { -1.0, -0.8, 0.8 },
        { 0, 0, 0 }, false,
        [repoRoot]() {
            Platform::Path p = Platform::Path::From(repoRoot + "/test/group/chamfer/chaining_test.slvs");
            if(!SS.LoadFromFile(p)) return hGroup{ 0 };
            SS.AfterNewFile();
            SS.GenerateAll(SolveSpaceUI::Generate::ALL);
            return SS.GW.activeGroup;
        }
    });

    return list;
}

int main(int argc, char **argv) {
    std::string outDir = "/tmp/chamfer_verify";
    std::string filter = "";
    std::string repoRoot = ".";
    for(int i = 1; i < argc; i++) {
        if(strcmp(argv[i], "--out") == 0 && i + 1 < argc) outDir = argv[++i];
        else if(strcmp(argv[i], "--filter") == 0 && i + 1 < argc) filter = argv[++i];
        else if(strcmp(argv[i], "--repo") == 0 && i + 1 < argc) repoRoot = argv[++i];
    }

    MkdirP(outDir);
    auto scenarios = BuildScenarios(repoRoot);
    std::vector<ScenarioResult> results;

    for(const auto &sc : scenarios) {
        if(!filter.empty() && sc.name.find(filter) == std::string::npos) continue;
        fprintf(stderr, "[verify] running %s ...\n", sc.name.c_str());
        ScenarioResult r = RunScenario(sc, outDir);
        fprintf(stderr, "         boolFail=%d tris=%d naked=%d inter=%d back=%d flipHack=%d hidden=%d face0=%d orig=%d cornerTri=%d strCap=%d vol=%.1f stl=%d step=%d\n",
                (int)r.boolean_failed, r.tris, r.naked_edges, r.self_inter,
                r.backfacing, r.flip_hack, r.hidden_tris, r.unassigned_face,
                r.origin_lines, r.corner_tri_hack, r.straight_fillet_cap,
                r.volume, (int)r.stl_ok, (int)r.step_ok);
        results.push_back(r);
    }

    // Emit score.json
    std::string jsonPath = outDir + "/score.json";
    FILE *f = fopen(jsonPath.c_str(), "w");
    fprintf(f, "{\n  \"scenarios\": [\n");
    for(size_t i = 0; i < results.size(); i++) {
        const auto &r = results[i];
        fprintf(f, "    {\"name\": \"%s\", \"desc\": \"%s\", \"boolean_failed\": %s, "
                   "\"tris\": %d, \"naked_edges\": %d, \"self_inter\": %d, "
                   "\"backfacing\": %d, \"flip_hack\": %d, \"hidden_tris\": %d, "
                   "\"unassigned_face\": %d, \"origin_lines\": %d, "
                   "\"corner_tri_hack\": %d, \"straight_fillet_cap\": %d, "
                   "\"volume\": %.4f, \"stl_ok\": %s, \"step_ok\": %s}%s\n",
                r.name.c_str(), r.desc.c_str(), r.boolean_failed ? "true" : "false",
                r.tris, r.naked_edges, r.self_inter, r.backfacing,
                r.flip_hack, r.hidden_tris, r.unassigned_face, r.origin_lines,
                r.corner_tri_hack, r.straight_fillet_cap,
                r.volume, r.stl_ok ? "true" : "false", r.step_ok ? "true" : "false",
                (i + 1 < results.size()) ? "," : "");
    }
    fprintf(f, "  ]\n}\n");
    fclose(f);
    return 0;
}
