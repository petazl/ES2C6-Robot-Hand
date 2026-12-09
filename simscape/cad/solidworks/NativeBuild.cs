// Compile with the installed SOLIDWORKS interop assemblies as described in build.ps1.
using System;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

class NativeBuild {
    [STAThread]
    static int Main(string[] args) {
        try {
            Console.WriteLine("Connecting to SOLIDWORKS...");
            ISldWorks sw = (ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application", true));
            Console.WriteLine("Revision " + sw.RevisionNumber());
            Console.WriteLine("Document count " + sw.GetDocumentCount());
            Console.WriteLine("Assembly template " + sw.GetUserPreferenceStringValue((int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly));
            return 0;
        } catch (Exception e) { Console.Error.WriteLine(e.ToString()); return 1; }
    }
}
