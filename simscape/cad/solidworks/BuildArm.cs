using System;
using System.IO;
using System.Linq;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

class BuildArm {
    static string[] groups = {"base","yaw","upper","fore","tool"};
    static double[,] pivots = {{104.95,53.65,132.59},{71.95,53.65,186.09},
        {71.95,60.31680711,265.81172654},{71.95,0.55,318.99}};
    static string folder = AppDomain.CurrentDomain.BaseDirectory;
    static string output = Path.Combine(folder, "Arm_" + DateTime.Now.ToString("yyyyMMdd_HHmmss"));
    static ISldWorks sw;
    static void Require(bool ok, string message) {
        if (!ok) throw new Exception(message);
    }
    static void Save(ModelDoc2 doc, string path) {
        int errors=0, warnings=0;
        Require(doc.Extension.SaveAs(path,0,1,null,ref errors,ref warnings), "Save failed " + errors);
        Console.WriteLine("Saved " + path + " warnings " + warnings);
    }
    static ModelDoc2 Import(int i) {
        string file = Path.GetFullPath(Path.Combine(folder,"..","reconstructed",groups[i]+".step"));
        int error=0;
        Console.WriteLine("Importing " + file);
        ModelDoc2 part = sw.LoadFile4(file,"r",null,ref error) as ModelDoc2;
        Require(part!=null && part.GetType()==1,"STEP import failed or returned an assembly " + error);
        object[] bodies = (object[])((PartDoc)part).GetBodies2(0,false);
        Console.WriteLine("Solid bodies: " + (bodies==null ? 0 : bodies.Length));
        Require(bodies!=null,"No solids");
        for(int j=Math.Max(0,i-1); j<=Math.Min(3,i); j++) {
            double x=pivots[j,0]/1000, y=pivots[j,1]/1000, z=pivots[j,2]/1000;
            part.ClearSelection2(true);
            SketchManager manager=part.SketchManager;
            manager.Insert3DSketch(true);
            Feature feature=(Feature)manager.ActiveSketch;
            manager.AddToDB=true;
            SketchSegment line=manager.CreateLine(x,y,z,x+(j==0?0:.02),y,z+(j==0?.02:0));
            manager.AddToDB=false;
            line.Select4(false,null);
            part.SketchAddConstraints("sgFIXED");
            manager.Insert3DSketch(true);
            feature.Name="Pivot"+j;
            feature.Select2(false,0);
            part.BlankSketch();
        }
        part.ClearSelection2(true);
        part.ViewZoomtofit2();
        Save(part,Path.Combine(output,"Arm_"+groups[i]+".SLDPRT"));
        return part;
    }
    static void Mate(ModelDoc2 model, Component2[] components,int j,bool parallel) {
        model.ClearSelection2(true);
        for(int i=j;i<=j+1;i++) {
            Feature feature=components[i].FeatureByName("Pivot"+j);
            Sketch sketch=(Sketch)feature.GetSpecificFeature2();
            SketchSegment line=(SketchSegment)((object[])sketch.GetSketchSegments())[0];
            SelectData data=((SelectionMgr)model.SelectionManager).CreateSelectData();
            data.Mark=1;
            bool ok=parallel ? line.Select4(true,data) :
                ((SketchPoint)((SketchLine)line).GetStartPoint2()).Select4(true,data);
            Require(ok,"Cannot select pivot "+j);
        }
        int err=0;
        int type=parallel?(int)swMateType_e.swMatePARALLEL:(int)swMateType_e.swMateCOINCIDENT;
        Mate2 mate=((AssemblyDoc)model).AddMate5(type,(int)swMateAlign_e.swMateAlignCLOSEST,
            false,0,0,0,0,0,0,0,0,false,false,0,out err);
        Console.WriteLine("Pivot "+j+" mate "+type+" status "+err);
        Require(mate!=null && err==1,"Mate failed");
        model.ClearSelection2(true);
    }
    static void Build() {
        Directory.CreateDirectory(output);
        ModelDoc2[] parts=Enumerable.Range(0,5).Select(Import).ToArray();
        string template=sw.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly);
        ModelDoc2 model=(ModelDoc2)sw.NewDocument(template,0,0,0);
        AssemblyDoc assembly=(AssemblyDoc)model;
        Component2[] components=new Component2[5];
        MathUtility math=(MathUtility)sw.GetMathUtility();
        for(int i=0;i<5;i++) {
            Component2 c=assembly.AddComponent5(parts[i].GetPathName(),0,"",false,"",0,0,0);
            components[i]=c;
            c.Select4(false,null,false);
            if(c.IsFixed()) assembly.UnfixComponent();
            c.Transform2=(MathTransform)math.CreateTransform(new double[]{1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0});
            if(i==0) { c.Select4(false,null,false); assembly.FixComponent(); }
            model.ClearSelection2(true);
        }
        for(int j=0;j<4;j++) {
            Mate(model,components,j,false);
            Mate(model,components,j,true);
        }
        model.ForceRebuild3(false);
        model.ShowNamedView2("*Isometric",7);
        model.ViewZoomtofit2();
        foreach(Component2 c in components)
            Console.WriteLine(c.Name2+" fixed="+c.IsFixed()+" status="+c.GetConstrainedStatus()+" pose="+
                string.Join(",",((double[])c.Transform2.ArrayData).Take(12).Select(n=>n.ToString("F5"))));
        Save(model,Path.Combine(output,"ES2C6_Arm.SLDASM"));
    }
    [STAThread] static int Main() {
        try {
            sw=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application",true));
            sw.Visible=true;
            int pref=(int)swUserPreferenceToggle_e.swMultiCAD_Enable3DInterconnect;
            bool prior=sw.GetUserPreferenceToggle(pref);
            try {
                sw.SetUserPreferenceToggle(pref,false);
                sw.CommandInProgress=true;
                Build();
            } finally {
                sw.CommandInProgress=false;
                sw.SetUserPreferenceToggle(pref,prior);
            }
            return 0;
        } catch(Exception e) { Console.Error.WriteLine(e); return 1; }
    }
}
