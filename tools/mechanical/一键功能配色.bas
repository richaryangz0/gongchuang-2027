Option Explicit

Function PaintValues(ByVal r As Double, ByVal g As Double, ByVal b As Double) As Variant
    Dim v(8) As Double
    v(0) = r: v(1) = g: v(2) = b
    v(3) = 0.3: v(4) = 0.75: v(5) = 0.22: v(6) = 0.18
    v(7) = 0: v(8) = 0
    PaintValues = v
End Function

Function AssemblyPalette(ByVal label As String) As Variant
    label = LCase(label)
    If InStr(label, "轴承") > 0 Or InStr(label, "bearing") > 0 Then
        AssemblyPalette = PaintValues(0.68, 0.73, 0.78)
    ElseIf InStr(label, "铜柱") > 0 Or InStr(label, "post") > 0 Then
        AssemblyPalette = PaintValues(0.76, 0.59, 0.28)
    ElseIf InStr(label, "托板") > 0 Then
        AssemblyPalette = PaintValues(0.22, 0.57, 0.62)
    ElseIf InStr(label, "电机") > 0 Or InStr(label, "35.sldprt") > 0 Or InStr(label, "42.sldprt") > 0 Or InStr(label, "舵机") > 0 Then
        AssemblyPalette = PaintValues(0.22, 0.32, 0.44)
    ElseIf InStr(label, "pcb") > 0 Or InStr(label, "主控板") > 0 Or InStr(label, "树莓派4b") > 0 Or InStr(label, "编码器空间") > 0 Then
        AssemblyPalette = PaintValues(0.12, 0.46, 0.32)
    ElseIf InStr(label, "轮胎") > 0 Or InStr(label, "全向轮") > 0 Or InStr(label, "80l") > 0 Or InStr(label, "同步带-") > 0 Or InStr(label, "同步带_") > 0 Or InStr(label, "皮带2") > 0 Then
        AssemblyPalette = PaintValues(0.16, 0.18, 0.21)
    ElseIf InStr(label, "轴") > 0 Or InStr(label, "螺") > 0 Or InStr(label, "挡圈") > 0 Then
        AssemblyPalette = PaintValues(0.42, 0.46, 0.51)
    ElseIf InStr(label, "齿轮") > 0 Or InStr(label, "齿条") > 0 Or InStr(label, "同步带轮") > 0 Then
        AssemblyPalette = PaintValues(0.79, 0.48, 0.20)
    ElseIf InStr(label, "打印") > 0 Or InStr(label, "罩") > 0 Or InStr(label, "线夹") > 0 Then
        AssemblyPalette = PaintValues(0.22, 0.57, 0.62)
    Else
        AssemblyPalette = PaintValues(0.53, 0.62, 0.71)
    End If
End Function

Function LeafLabel(ByVal name As String) As String
    Dim n As Long
    n = InStrRev(name, "\")
    If n > 0 Then name = Mid(name, n + 1)
    n = InStrRev(name, "/")
    If n > 0 Then name = Mid(name, n + 1)
    LeafLabel = name
End Function

Sub WritePaintLog(ByVal sw As Object, ByVal kind As String, ByVal count As Long, ByVal skipped As Long)
    Dim fs As Object, f As Object, folder As String
    Set fs = CreateObject("Scripting.FileSystemObject")
    folder = fs.GetParentFolderName(sw.GetCurrentMacroPathName)
    Set f = fs.CreateTextFile(folder & "\" & kind & "_运行记录.txt", True, True)
    f.WriteLine "时间=" & CStr(Now)
    f.WriteLine "处理=" & count
    f.WriteLine "跳过=" & skipped
    f.WriteLine "只改变外观，不改变材料物性、尺寸、特征和配合；未自动保存模型。"
    f.Close
End Sub

Sub AssemblyColorMain()
    Dim sw As Object, doc As Object, part As Object, c As Object
    Dim comps As Variant, i As Long, count As Long, skipped As Long, values As Variant
    Set sw = Application.SldWorks
    Set doc = sw.ActiveDoc
    If doc Is Nothing Then Exit Sub
    If doc.GetType <> 2 Then
        MsgBox "请先打开装配体，再运行装配体一键上色。": Exit Sub
    End If
    comps = doc.GetComponents(False)
    If IsEmpty(comps) Then Exit Sub
    For i = LBound(comps) To UBound(comps)
        Set c = comps(i)
        Set part = c.GetModelDoc2
        If part Is Nothing Then
            skipped = skipped + 1
        ElseIf part.GetType = 1 Then
            values = AssemblyPalette(LeafLabel(c.Name2) & " " & LeafLabel(c.GetPathName))
            On Error Resume Next
            Err.Clear
            c.MaterialPropertyValues = values
            If Err.Number = 0 Then count = count + 1 Else skipped = skipped + 1
            On Error GoTo 0
        End If
    Next i
    doc.GraphicsRedraw2
    WritePaintLog sw, "装配体配色", count, skipped
End Sub

Sub PartColorMain()
    Dim sw As Object, doc As Object, feat As Object, values As Variant
    Dim kind As String, count As Long, skipped As Long, ok As Boolean, painted As Variant
    Set sw = Application.SldWorks
    Set doc = sw.ActiveDoc
    If doc Is Nothing Then Exit Sub
    If doc.GetType <> 1 Then
        MsgBox "请先打开零件，再运行零件一键上色。": Exit Sub
    End If
    doc.MaterialPropertyValues = PaintValues(0.55, 0.65, 0.74)
    Set feat = doc.FirstFeature
    Do While Not feat Is Nothing
        kind = feat.GetTypeName2
        values = Empty
        If kind = "Extrusion" Then values = PaintValues(0.48, 0.64, 0.76)
        If kind = "Revolution" Then values = PaintValues(0.74, 0.59, 0.32)
        If kind = "Cut" Or kind = "ICE" Then values = PaintValues(0.31, 0.62, 0.62)
        If kind = "Fillet" Or kind = "Chamfer" Then values = PaintValues(0.70, 0.76, 0.81)
        If Not IsEmpty(values) Then
            On Error Resume Next
            Err.Clear
            feat.SetMaterialPropertyValues2 values, 1, Empty
            painted = feat.GetMaterialPropertyValues2(1, Empty)
            ok = False
            If IsArray(painted) Then
                ' SOLIDWORKS stores display RGB on 8-bit channels.
                ok = Abs(painted(0) - values(0)) <= 1# / 255# And Abs(painted(1) - values(1)) <= 1# / 255# And Abs(painted(2) - values(2)) <= 1# / 255#
            End If
            If Err.Number = 0 And ok Then count = count + 1 Else skipped = skipped + 1
            On Error GoTo 0
        End If
        Set feat = feat.GetNextFeature
    Loop
    doc.GraphicsRedraw2
    WritePaintLog sw, "零件配色", count, skipped
End Sub

Sub main()
    Dim sw As Object, doc As Object
    Set sw = Application.SldWorks
    Set doc = sw.ActiveDoc
    If doc Is Nothing Then Exit Sub
    If doc.GetType = 2 Then AssemblyColorMain
    If doc.GetType = 1 Then PartColorMain
End Sub
