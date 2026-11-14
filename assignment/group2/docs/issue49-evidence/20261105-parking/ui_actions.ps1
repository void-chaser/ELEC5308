param([int]$ProcessId, [string]$Action = "inspect", [int]$Index = -1, [int]$X = 0, [int]$Y = 0, [string]$Shot = "")
Add-Type -AssemblyName System.Windows.Forms,System.Drawing,UIAutomationClient,UIAutomationTypes
if (-not ("Win32Ui" -as [type])) {
Add-Type @'
using System;
using System.Runtime.InteropServices;
public class Win32Ui {
  [DllImport("user32.dll")] public static extern void mouse_event(uint f, uint dx, uint dy, uint d, IntPtr e);
  [DllImport("user32.dll")] public static extern bool SetCursorPos(int X, int Y);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  public static void Click(int x,int y){ SetCursorPos(x,y); System.Threading.Thread.Sleep(160); mouse_event(0x0002,0,0,0,IntPtr.Zero); System.Threading.Thread.Sleep(70); mouse_event(0x0004,0,0,0,IntPtr.Zero); }
  public static void DoubleClick(int x,int y){ SetCursorPos(x,y); System.Threading.Thread.Sleep(160); for(int i=0;i<2;i++){ mouse_event(0x0002,0,0,0,IntPtr.Zero); System.Threading.Thread.Sleep(40); mouse_event(0x0004,0,0,0,IntPtr.Zero); System.Threading.Thread.Sleep(120);} }
}
'@
}
$root=[System.Windows.Automation.AutomationElement]::RootElement
$cond=New-Object System.Windows.Automation.PropertyCondition([System.Windows.Automation.AutomationElement]::ProcessIdProperty,$ProcessId)
$win=$root.FindFirst([System.Windows.Automation.TreeScope]::Children,$cond)
if (-not $win) { "NO_WINDOW"; exit 1 }
[Win32Ui]::SetForegroundWindow([IntPtr]$win.Current.NativeWindowHandle) | Out-Null
Start-Sleep -Milliseconds 400
if ($Action -eq "shot") {
  $b=[System.Windows.Forms.Screen]::PrimaryScreen.Bounds
  $bmp=New-Object System.Drawing.Bitmap $b.Width,$b.Height
  $g=[System.Drawing.Graphics]::FromImage($bmp)
  $g.CopyFromScreen($b.Location,[System.Drawing.Point]::Empty,$b.Size)
  $bmp.Save($Shot,[System.Drawing.Imaging.ImageFormat]::Png)
  $g.Dispose(); $bmp.Dispose()
  "SAVED $Shot"
  exit 0
}
if ($Action -eq "click") { [Win32Ui]::Click($X,$Y); "CLICK $X $Y"; exit 0 }
if ($Action -eq "dblclick") { [Win32Ui]::DoubleClick($X,$Y); "DBLCLICK $X $Y"; exit 0 }
if ($Action -eq "key") { [System.Windows.Forms.SendKeys]::SendWait($Shot); "KEY $Shot"; exit 0 }
if ($Action -eq "scrolltree") {
  [Win32Ui]::Click(150,700) | Out-Null
  Start-Sleep -Milliseconds 200
  [System.Windows.Forms.SendKeys]::SendWait("^{END}")
  Start-Sleep -Milliseconds 800
}
if ($Action -eq "selectego") {
  [Win32Ui]::Click(150,700) | Out-Null
  Start-Sleep -Milliseconds 200
  [System.Windows.Forms.SendKeys]::SendWait("^{END}")
  Start-Sleep -Milliseconds 800
  $items=$win.FindAll([System.Windows.Automation.TreeScope]::Descendants,(New-Object System.Windows.Automation.PropertyCondition([System.Windows.Automation.AutomationElement]::ControlTypeProperty,[System.Windows.Automation.ControlType]::TreeItem)))
  foreach($i in $items){ if($i.Current.Name -match 'EGO_GROUP2_RED_CAR'){ $r=$i.Current.BoundingRectangle; "EGO "+$r; [Win32Ui]::Click([int]($r.Left+80),[int]($r.Top+13)); exit 0 } }
  "EGO_NOT_FOUND"; exit 1
}
# inspect: toolbar buttons + window children + tree matches
"WINDOW: "+$win.Current.Name
$ch=$win.FindAll([System.Windows.Automation.TreeScope]::Descendants,[System.Windows.Automation.Condition]::TrueCondition)
$i=0
foreach($c in $ch){
  $i++
  $t=$c.Current.ControlType.ProgrammaticName
  if($t -match 'Button|Document|ComboBox|Edit|List|Custom|Window|Pane|TreeItem'){
    $r=$c.Current.BoundingRectangle
    if($t -ne 'TreeItem' -or $c.Current.Name -match 'EGO'){ "["+$i+"] "+$t+" | '"+$c.Current.Name+"' | help='"+$c.Current.HelpText+"' | "+$r }
  }
}
