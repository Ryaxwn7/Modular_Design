using System;
using System.Runtime.InteropServices;
using System.Runtime.InteropServices.ComTypes;
using SolidWorks.Interop.sldworks;

public static class SolidWorksSession {
    [DllImport("ole32.dll")] static extern int GetRunningObjectTable(int reserved,out IRunningObjectTable table);
    [DllImport("ole32.dll")] static extern int CreateBindCtx(int reserved,out IBindCtx context);

    public static ISldWorks Connect(int processId) {
        if(processId==0)return (ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
        IRunningObjectTable table; IBindCtx context;
        Marshal.ThrowExceptionForHR(GetRunningObjectTable(0,out table));
        Marshal.ThrowExceptionForHR(CreateBindCtx(0,out context));
        IEnumMoniker entries;table.EnumRunning(out entries);
        var entry=new IMoniker[1];
        string expected="SolidWorks_PID_"+processId;
        while(entries.Next(1,entry,IntPtr.Zero)==0) {
            string name;
            try {entry[0].GetDisplayName(context,null,out name);} catch(COMException){continue;}
            if(!name.TrimStart('!').Equals(expected,StringComparison.OrdinalIgnoreCase))continue;
            object value;table.GetObject(entry[0],out value);
            var app=(ISldWorks)value;
            if(app.GetProcessID()!=processId)throw new InvalidOperationException("SolidWorks process identity changed");
            return app;
        }
        throw new InvalidOperationException("No registered SolidWorks session for process "+processId);
    }
}
