// Draws a part in SolidWorks from a recipe file: sketches, extrusions, combines. Every step is checked against the expected volume and box.
//   SwBuild.exe part RECIPE.txt OUT.SLDPRT [first N steps]        C# 5, built with the .NET Framework csc.exe; see README.md
using System; using System.IO; using System.Linq; using System.Collections.Generic; using System.Globalization; using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks; using SolidWorks.Interop.swconst;
class Body { public string id; public double vol; public double[] bb; }
class Step { public char t; public string op, main, lab; public List<string> ids = new List<string>(); public double[] v; public List<string[]> ent = new List<string[]>(); public List<Body> o = new List<Body>(); }
static class P {
  static readonly CultureInfo C = CultureInfo.InvariantCulture; static double D(string s) { return double.Parse(s, C); }
  static ISldWorks sw; static IModelDoc2 doc; static IPartDoc part; static ISketchManager sk; static IFeatureManager fm; static int loose = 0; static ISelectionMgr sel;
  static Dictionary<string, string> name = new Dictionary<string, string>();          // recipe body -> SolidWorks body name
  static Dictionary<string, IFeature> planes = new Dictionary<string, IFeature>(); static IFeature[] basePl = new IFeature[3];
  static Dictionary<string, int> combo = new Dictionary<string, int>(); static Dictionary<string, int> used = new Dictionary<string, int>();
  static List<IBody2> Bodies() { var a = part.GetBodies2((int)swBodyType_e.swSolidBody, false) as object[]; return a == null ? new List<IBody2>() : a.Cast<IBody2>().ToList(); }
  static double Vol(IBody2 b) { return ((double[])b.GetMassProperties(1.0))[3] * 1e9; }
  static double[] Box(IBody2 b) {
    var r = new double[6]; var ax = new[] { new double[] { 1, 0, 0 }, new double[] { 0, 1, 0 }, new double[] { 0, 0, 1 } };
    for (int i = 0; i < 3; i++) { double x, y, z; b.GetExtremePoint(-ax[i][0], -ax[i][1], -ax[i][2], out x, out y, out z); r[2 * i] = 1e3 * new[] { x, y, z }[i]; b.GetExtremePoint(ax[i][0], ax[i][1], ax[i][2], out x, out y, out z); r[2 * i + 1] = 1e3 * new[] { x, y, z }[i]; }
    return r; }
  static double Off(double[] a, double[] b) { double m = 0; for (int i = 0; i < 6; i++) m = Math.Max(m, Math.Abs(a[i] - b[i])); return m; }
  static bool Good(IBody2 b, Body e) { return Off(Box(b), e.bb) < 0.03 && Math.Abs(Vol(b) - e.vol) < 0.02 + 1e-3 * e.vol; }
  static void Rename(IFeature f, string n) { int k; used.TryGetValue(n, out k); used[n] = k + 1; f.Name = k == 0 ? n : n + " " + (k + 1); }
  static double[] X(double[] m, double x, double y, double z) { double s = m[12]; return new[] { (x * m[0] + y * m[3] + z * m[6]) * s + m[9], (x * m[1] + y * m[4] + z * m[7]) * s + m[10], (x * m[2] + y * m[5] + z * m[8]) * s + m[11] }; }
  static IFeature Plane(double[] n, out int axis) {
    axis = -1; for (int i = 0; i < 3; i++) if (Math.Abs(n[i]) > 1 - 1e-9) { axis = i; return basePl[i]; }
    var u = (double[])n.Clone(); for (int i = 0; i < 3; i++) if (Math.Abs(u[i]) > 1e-9) { if (u[i] < 0) for (int j = 0; j < 3; j++) u[j] = -u[j]; break; }
    string key = string.Join(" ", u.Select(q => Math.Round(q, 7).ToString(C)).ToArray()); IFeature f; if (planes.TryGetValue(key, out f)) return f;
    int k = 0; for (int i = 1; i < 3; i++) if (Math.Abs(u[i]) < Math.Abs(u[k])) k = i; var e = new double[3]; e[k] = 1;
    var a = Cross(u, e); var l = Math.Sqrt(a.Sum(q => q * q)); a = a.Select(q => q / l).ToArray(); var b = Cross(u, a); double L = .05;
    doc.ClearSelection2(true); sk.Insert3DSketch(true); sk.AddToDB = true; var p0 = sk.CreatePoint(0, 0, 0); var p1 = sk.CreatePoint(a[0] * L, a[1] * L, a[2] * L); var p2 = sk.CreatePoint(b[0] * L, b[1] * L, b[2] * L); sk.AddToDB = false;
    var s3 = doc.SketchManager.ActiveSketch as IFeature; sk.Insert3DSketch(true); doc.ClearSelection2(true);
    var sd = (SelectData)sel.CreateSelectData(); int z = 0; foreach (var p in new[] { p0, p1, p2 }) { sd.Mark = z++; ((ISketchPoint)p).Select4(true, sd); }
    f = fm.InsertRefPlane(4, 0, 4, 0, 4, 0) as IFeature; if (f == null) throw new Exception("plane failed " + key);
    string nm = "Tilted plane " + (planes.Count + 1); if (s3 != null) { s3.Name = nm + " points"; doc.ClearSelection2(true); s3.Select2(false, 0); doc.BlankSketch(); } f.Name = nm; doc.ClearSelection2(true); f.Select2(false, 0); doc.BlankRefGeom(); planes[key] = f; return f; }
  static double[] Cross(double[] a, double[] b) { return new[] { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] }; }
  static IFeature Extrude(Step s) {
    double d0 = s.v[0], d1 = s.v[1], g = s.v[2]; var n = new[] { s.v[3], s.v[4], s.v[5] }; int axis; var pl = Plane(n, out axis);
    doc.ClearSelection2(true); pl.Select2(false, 0); sk.InsertSketch(true); var act = sk.ActiveSketch as ISketch; if (act == null) throw new Exception("no sketch"); var m = (double[])act.ModelToSketchTransform.ArrayData;
    sk.AddToDB = true; sk.DisplayWhenAdded = false;
    foreach (var e in s.ent) { var q = e.Skip(1).Select(w => D(w) * 1e-3).ToArray(); var a = X(m, q[0], q[1], q[2]);
      if (Math.Abs(a[2]) > 1e-8) throw new Exception("sketch plane wrong " + a[2]); object r;
      if (e[0] == "C") r = sk.CreateCircleByRadius(a[0], a[1], 0, q[3]);
      else { var b = X(m, q[3], q[4], q[5]); if (e[0] == "L") r = sk.CreateLine(a[0], a[1], 0, b[0], b[1], 0); else { var c = X(m, q[6], q[7], q[8]); r = sk.Create3PointArc(a[0], a[1], 0, c[0], c[1], 0, b[0], b[1], 0); } }
      if (r == null) throw new Exception("sketch entity failed"); }
    sk.AddToDB = false; sk.DisplayWhenAdded = true; act.MergePoints(1e-7);
    if (s.ent.All(e => e[0] == "L")) { var sp = act.GetSketchPoints2() as object[]; if (sp == null || sp.Length != s.ent.Count) loose++; }
    var sf = (IFeature)act; sk.InsertSketch(true); Rename(sf, "Sk " + s.lab);
    // direction and start side are found once per kind of plane by looking at the body that comes out
    string key = pl.Name + (d0 < 0) + (n.First(q => Math.Abs(q) > 1e-9) > 0); int c0; combo.TryGetValue(key, out c0); double depth = (d1 - d0) * 1e-3, ang = Math.Atan(Math.Abs(g));
    for (int t = 0; t < 4; t++) { int c = (c0 + t) % 4; doc.ClearSelection2(true); sf.Select2(false, 0); bool st = Math.Abs(d0) > 1e-7; if (!st && (c & 2) != 0) continue;
      var f = fm.FeatureExtrusion3(true, false, (c & 1) != 0, 0, 0, depth, 0, g != 0, false, g > 0, false, ang, 0, false, false, false, false, false, true, true, st ? 3 : 0, Math.Abs(d0) * 1e-3, (c & 2) != 0) as IFeature;
      if (f == null) continue; var fa = f.GetFaces() as object[]; var bd = ((IFace2)fa[0]).GetBody() as IBody2;
      if (Good(bd, s.o[0])) { combo[key] = c; name[s.o[0].id] = bd.Name; Rename(f, s.lab); var fb = ((IFace2)((object[])f.GetFaces())[0]).GetBody() as IBody2; name[s.o[0].id] = fb.Name; return f; }
      if (System.Environment.GetEnvironmentVariable("SWV") == "1") Console.WriteLine("   try " + c + " vol " + Vol(bd).ToString("F3", C) + " want " + s.o[0].vol + " box " + string.Join(",", Box(bd).Select(q => q.ToString("F2", C)).ToArray()) + " want " + string.Join(",", s.o[0].bb.Select(q => q.ToString("F2", C)).ToArray()));
      doc.ClearSelection2(true); f.Select2(false, 0); doc.Extension.DeleteSelection2(0); }
    throw new Exception("extrude never matched"); }
  static IBody2 Get(string id, List<IBody2> bs) { var b = bs.FirstOrDefault(q => q.Name == name[id]); if (b == null) throw new Exception("lost body " + id + " " + name[id]); return b; }
  static void Settle(Step s, HashSet<string> before, IFeature f) {
    Rename(f, s.lab + (s.t == 'K' ? " " + s.op : " copy")); var bs = Bodies(); var gone = new HashSet<string>(name.Values); var free = bs.Where(b => !before.Contains(b.Name)).ToList();
    var inp = new HashSet<string>(s.ids.Concat(s.main == null ? new string[0] : new[] { s.main }).Select(i => name[i])); if (s.t == 'K') free.AddRange(bs.Where(b => before.Contains(b.Name) && inp.Contains(b.Name)));
    foreach (var e in s.o) { var h = free.FirstOrDefault(b => Good(b, e)); if (h == null) throw new Exception("result differs: want " + e.vol + " got " + string.Join(" ", free.Select(b => b.Name + "=" + Vol(b).ToString("F2", C)).ToArray())); free.Remove(h); name[e.id] = h.Name; } }
  static void Combine(Step s) {
    var bs = Bodies(); var before = new HashSet<string>(bs.Select(b => b.Name)); var M = Get(s.main, bs); var T = s.ids.Select(i => Get(i, bs)).ToList();
    int op = s.op == "add" ? (int)swBodyOperationType_e.SWBODYADD : s.op == "cut" ? (int)swBodyOperationType_e.SWBODYCUT : (int)swBodyOperationType_e.SWBODYINTERSECT;
    doc.ClearSelection2(true); IFeature f = null; var tools = (s.op == "cut" ? T : new[] { M }.Concat(T)).Select(b => new DispatchWrapper(b)).ToArray();
    f = fm.InsertCombineFeature(op, s.op == "cut" ? (Body2)M : null, tools) as IFeature;
    if (f == null) { doc.ClearSelection2(true); var sd = (SelectData)sel.CreateSelectData(); if (s.op == "cut") { sd.Mark = 1; M.Select2(false, sd); } sd.Mark = 2; foreach (var b in s.op == "cut" ? T : new[] { M }.Concat(T)) b.Select2(true, sd); f = fm.InsertCombineFeature(op, null, null) as IFeature; }
    if (f == null) throw new Exception("combine failed"); Settle(s, before, f); }
  static void Copy(Step s) {
    var bs = Bodies(); var before = new HashSet<string>(bs.Select(b => b.Name)); doc.ClearSelection2(true); var sd = (SelectData)sel.CreateSelectData(); sd.Mark = 1; Get(s.ids[0], bs).Select2(false, sd); bool zero = s.v.All(q => q == 0);
    var f = fm.InsertMoveCopyBody2(s.v[0] * 1e-3, s.v[1] * 1e-3, s.v[2] * 1e-3, 0, 0, 0, 0, 0, 0, zero ? 2 * Math.PI : 0, true, 1) as IFeature; if (f == null) throw new Exception("copy failed"); Settle(s, before, f); }
  static int Main(string[] a) {
    var steps = new List<Step>(); string[] fin = null; double[] tot = null, col = null; Step cur = null;
    foreach (var l in File.ReadAllLines(a[1])) { var bar = l.Split('|'); var w = bar[0].Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
      if (l == ".") steps.Add(cur); else if (w[0] == "COLOR") col = w.Skip(1).Select(D).ToArray(); else if (w[0] == "VOL") tot = w.Skip(1).Select(D).ToArray(); else if (w[0] == "FINAL") fin = w[1].Split(','); else if (w[0] == "PART") { }
      else if (w[0] == "O") cur.o.Add(new Body { id = w[1], vol = D(w[2]), bb = w.Skip(3).Select(D).ToArray() });
      else if (bar.Length > 1) { cur = new Step { t = w[0][0], lab = bar[1].Trim() }; if (cur.t == 'E') cur.v = w.Skip(1).Select(D).ToArray(); else if (cur.t == 'K') { cur.op = w[1]; cur.main = w[2]; cur.ids.AddRange(w[3].Split(',')); } else { cur.ids.AddRange(w[1].Split(',')); cur.v = w.Skip(2).Select(D).ToArray(); } }
      else cur.ent.Add(w); }
    sw = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application"); int max = a.Length > 3 ? int.Parse(a[3]) : int.MaxValue, done = 0; var t0 = DateTime.Now; int ret = 0;
    string tpl = sw.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplatePart); doc = (IModelDoc2)sw.NewDocument(tpl, 0, 0, 0); if (doc == null) { Console.WriteLine("no part template: " + tpl); return 2; }
    part = (IPartDoc)doc; sk = doc.SketchManager; fm = doc.FeatureManager; sel = (ISelectionMgr)doc.SelectionManager;
    var order = new List<IFeature>(); for (var f = (IFeature)doc.FirstFeature(); f != null; f = (IFeature)f.GetNextFeature()) if (f.GetTypeName2() == "RefPlane") order.Add(f); basePl[2] = order[0]; basePl[1] = order[1]; basePl[0] = order[2];      // Front = XY, Top = XZ, Right = YZ
    sw.CommandInProgress = true; fm.EnableFeatureTree = false; var view = doc.ActiveView as IModelView; if (view != null) view.EnableGraphicsUpdate = false;
    try { foreach (var s in steps) { if (done >= max) break;
        try { if (s.t == 'E') Extrude(s); else if (s.t == 'K') Combine(s); else if (s.t == 'P') Copy(s); else { var bs = Bodies(); doc.ClearSelection2(true); var sd = (SelectData)sel.CreateSelectData(); foreach (var i in s.ids) Get(i, bs).Select2(true, sd); var f = fm.InsertDeleteBody2(false) as IFeature; if (f == null) throw new Exception("delete body failed"); Rename(f, s.lab); } }
        catch (Exception e) { Console.WriteLine("STOP at step " + (done + 1) + " " + s.t + " " + s.op + " [" + s.lab + "]: " + e.Message); ret = 1; break; }
        done++; if (done % 25 == 0) Console.WriteLine(done + "/" + steps.Count + "  " + (DateTime.Now - t0).TotalSeconds.ToString("F0") + " s"); } }
    finally { sw.CommandInProgress = false; fm.EnableFeatureTree = true; if (view != null) view.EnableGraphicsUpdate = true; }
    foreach (var b in Bodies()) Console.WriteLine("body " + b.Name + " " + Vol(b).ToString("F2", C) + " mm3  box " + string.Join(" ", Box(b).Select(q => q.ToString("F2", C)).ToArray()));
    Console.WriteLine("want " + tot[0].ToString("F2", C) + " mm3  box " + string.Join(" ", tot.Skip(1).Select(q => q.ToString("F2", C)).ToArray()) + "   steps " + done + "/" + steps.Count);
    Console.WriteLine("straight-line sketches with unmerged ends: " + loose);
    if (ret != 0) { if (System.Environment.GetEnvironmentVariable("SWKEEP") != "1") sw.CloseDoc(doc.GetTitle()); Console.WriteLine("NOT SAVED"); return ret; }
    var mp = new double[] { col[0], col[1], col[2], 1, 1, .3, .3, 0, 0 }; doc.Extension.SetMaterialPropertyValues(mp, 2, null); foreach (var b in Bodies()) ((Body2)b).MaterialPropertyValues2 = mp;      // worked from a separate helper; not yet run from here doc.ForceRebuild3(false); doc.ShowNamedView2("*Isometric", 7); doc.ViewZoomtofit2();
    int er = 0, wa = 0; bool ok = doc.Extension.SaveAs(a[2], 0, 1, null, ref er, ref wa); Console.WriteLine("saved " + ok + " " + er + " " + a[2]); if (!ok) return 3; sw.CloseDoc(doc.GetTitle()); return ret; }
}
