import Cocoa
import AVFoundation

struct BallReply: Decodable {
    let state: String
    let circle: [Double]?
}
let ballMode = Bundle.main.bundleIdentifier == "local.bori.hp.ball"
let app = NSApplication.shared
let window = NSWindow(contentRect:NSRect(x:0,y:0,width:864,height:750),styleMask:[.titled,.closable,.miniaturizable],backing:.buffered,defer:false)
let root = window.contentView!
let bg = NSColor(red:0.046,green:0.085,blue:0.13,alpha:1)
window.backgroundColor = bg
window.title = "Bori   /   HP Webcam 1300     •     Local preview"
func label(_ y:Int,_ size:CGFloat,_ text:String) -> NSTextField {
    let field = NSTextField(labelWithString:text)
    field.frame = NSRect(x:20,y:y,width:824,height:Int(size)+10)
    field.font = NSFont.monospacedSystemFont(ofSize:size,weight:.medium)
    field.textColor = .white
    root.addSubview(field)
    return field
}
let header = label(704,17,"Waiting for camera permission…")
header.frame.size.width = 620
let footer = label(7,13,ballMode ? "Amber = yellow ball    •    Preview only    •    D toggles detection    •    ⌘Q closes" : "Amber = step edge    •    Cyan = path boundary    •    D toggles detection    •    ⌘Q closes")
let statusURL = Bundle.main.bundleURL.deletingLastPathComponent().appendingPathComponent(ballMode ? "BoriBall.status" : "BoriLive.status")
func status(_ value:String) {
    header.stringValue = value
    try? value.write(to:statusURL,atomically:true,encoding:.utf8)
}
let previewBox = NSView(frame:NSRect(x:0,y:38,width:864,height:648))
previewBox.wantsLayer = true
root.addSubview(previewBox)
let session = AVCaptureSession()
let worker = Process()
let input = Pipe(), output = Pipe()
let queue = DispatchQueue(label:"bori.hp")
let paths = [CAShapeLayer(),CAShapeLayer()]
class Live:NSObject, AVCaptureVideoDataOutputSampleBufferDelegate,NSWindowDelegate {
    var last = Date(), count = 0, fps = 0, streak = 0
    var previous = ""
    // UI state stays on the main thread. The capture queue owns activeGeneration.
    var generation = 0
    var activeGeneration: Int? = 0
    var checkPhase = 0
    @objc func toggleDetection(_ sender: NSButton) {
        generation += 1
        let enabled = generation % 2 == 0
        let next = generation
        sender.title = enabled ? "Turn detection off" : "Turn detection on"
        for path in paths { path.path = nil }
        header.textColor = .white
        status(enabled ? "BORI   /   Starting detection…" : "BORI   /   Detection off    •    Camera only")
        queue.async {
            self.activeGeneration = enabled ? next : nil
            self.streak = 0
            self.count = 0
            self.fps = 0
            self.last = Date()
            self.previous = ""
        }
    }
    func windowWillClose(_ notification:Notification) { app.terminate(nil) }
    func captureOutput(_ out:AVCaptureOutput,didOutput sample:CMSampleBuffer,from connection:AVCaptureConnection) {
        guard let frameGeneration = activeGeneration else { return }
        guard let pix = CMSampleBufferGetImageBuffer(sample), worker.isRunning else { return }
        CVPixelBufferLockBaseAddress(pix,.readOnly)
        let stride = CVPixelBufferGetBytesPerRowOfPlane(pix,0)
        guard CVPixelBufferGetWidth(pix)==640, CVPixelBufferGetHeight(pix)==480,
              let raw = CVPixelBufferGetBaseAddressOfPlane(pix,0) else {
            CVPixelBufferUnlockBaseAddress(pix,.readOnly)
            DispatchQueue.main.async {status("Unsupported camera format")}
            return
        }
        var data = Data(capacity:640 * (ballMode ? 720 : 480))
        for i in 0..<480 {data.append(raw.advanced(by:i*stride).assumingMemoryBound(to:UInt8.self),count:640)}
        if ballMode {
            guard let uv = CVPixelBufferGetBaseAddressOfPlane(pix,1) else {
                CVPixelBufferUnlockBaseAddress(pix,.readOnly)
                DispatchQueue.main.async { status("Missing camera colour plane") }
                return
            }
            let pitch = CVPixelBufferGetBytesPerRowOfPlane(pix,1)
            for row in 0..<240 {
                data.append(uv.advanced(by:row*pitch).assumingMemoryBound(to:UInt8.self),count:640)
            }
        }
        CVPixelBufferUnlockBaseAddress(pix,.readOnly)
        do {
            try input.fileHandleForWriting.write(contentsOf:data)
            let reply = output.fileHandleForReading.availableData
            let ball = ballMode ? try JSONDecoder().decode(BallReply.self,from:reply) : nil
            let groups = ballMode ? [[],[]] : try JSONDecoder().decode([[[Int]]].self,from:reply)
            count += 1
            if Date().timeIntervalSince(last)>1 {
                fps = Int((Double(count)/Date().timeIntervalSince(last)).rounded())
                last = Date()
                count = 0
            }
            let n = groups[0].count
            streak = n>=3 ? streak+1 : 0
            let name = streak>=3 ? "POSSIBLE STAIRS" : n>0 ? "EDGE CANDIDATE" : groups[1].count==2 ? "PATH BORDERS" : "TERRAIN UNKNOWN"
            let title = ball.map { "BORI   /   \($0.state)   •   HP 1300   •   \(fps) fps" } ?? "BORI   /   \(name)     •     \(n) cross edges     •     \(fps) fps"
            let log = title != previous
            previous = title
            DispatchQueue.main.async {
                guard frameGeneration == self.generation else { return }
                CATransaction.begin()
                CATransaction.setDisableActions(true)
                for i in 0...1 {
                    let path = CGMutablePath()
                    if i == 0, let circle = ball?.circle, circle.count == 3 {
                        let r = circle[2]*1.35
                        path.addEllipse(in:CGRect(x:circle[0]*1.35-r,y:648-circle[1]*1.35-r,
                                                  width:2*r,height:2*r))
                    }
                    for l in groups[i] {
                        path.move(to:CGPoint(x:Double(l[0])*1.35,y:648-Double(l[1])*1.35))
                        path.addLine(to:CGPoint(x:Double(l[2])*1.35,y:648-Double(l[3])*1.35))
                    }
                    paths[i].path = path
                }
                if log { status(title) }
                header.textColor = n>0 ? .systemOrange : .white
                CATransaction.commit()
                if CommandLine.arguments.contains("--check-toggle") && self.checkPhase == 0 {
                    self.checkPhase = 1
                    toggle.performClick(nil)
                    DispatchQueue.main.asyncAfter(deadline:.now()+1) {
                        let paused = queue.sync { self.activeGeneration == nil && self.count == 0 }
                        guard paused && session.isRunning && paths.allSatisfy({$0.path == nil})
                              && header.stringValue.contains("Detection off") else {
                            status("Toggle check failed")
                            return
                        }
                        self.checkPhase = 2
                        toggle.performClick(nil)
                    }
                } else if self.checkPhase == 2 && frameGeneration == 2 {
                    self.checkPhase = 3
                    try? "PASS: paused, cleared overlays, camera stayed on, resumed".write(
                        to:FileManager.default.temporaryDirectory.appendingPathComponent("BoriLive-toggle-check.txt"),
                        atomically:true,encoding:.utf8)
                }
            }
        } catch {
            DispatchQueue.main.async { if frameGeneration == self.generation { status("Detector error — reopen preview") } }
        }
    }
    func start() {
        do {
            let devices = AVCaptureDevice.DiscoverySession(deviceTypes:[.external],mediaType:.video,position:.unspecified).devices
            guard let hp = devices.first(where:{$0.localizedName.contains("HP Webcam 1300")}) else {status("HP Webcam 1300 unavailable");return}
            let source = try AVCaptureDeviceInput(device:hp)
            let sink = AVCaptureVideoDataOutput()
            sink.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String:kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange]
            sink.alwaysDiscardsLateVideoFrames = true
            sink.setSampleBufferDelegate(self,queue:queue)
            session.addInput(source)
            guard session.canSetSessionPreset(.vga640x480),session.canAddOutput(sink) else {status("640 x 480 unavailable");return}
            session.sessionPreset = .vga640x480
            session.addOutput(sink)
            let layer = AVCaptureVideoPreviewLayer(session:session)
            layer.frame = previewBox.bounds
            previewBox.layer!.addSublayer(layer)
            for i in 0...1 {
                let line = paths[i]
                line.frame = previewBox.bounds
                line.strokeColor = (i==0 ? NSColor.systemOrange : NSColor.cyan).cgColor
                line.fillColor = nil
                line.lineWidth = 4
                line.lineCap = .round
                layer.addSublayer(line)
            }
            let folder = Bundle.main.bundleURL.deletingLastPathComponent()
            worker.executableURL = folder.appendingPathComponent(".venv/hp-mac/bin/python")
            worker.arguments = ["-I",folder.appendingPathComponent(ballMode ? "tools/hp_mac/ball.py" : "tools/hp_mac/detect.py").path]
            worker.standardInput = input
            worker.standardOutput = output
            try worker.run()
            toggle.isEnabled = true
            status("HP Webcam 1300   /   Starting camera…")
            DispatchQueue.global().async {session.startRunning()}
        } catch {status(error.localizedDescription)}
    }
}
let live = Live()
let toggle = NSButton(title:"Turn detection off",target:live,action:#selector(Live.toggleDetection(_:)))
toggle.bezelStyle = .rounded
toggle.controlSize = .large
toggle.frame = NSRect(x:644,y:698,width:202,height:40)
toggle.keyEquivalent = "d"
toggle.keyEquivalentModifierMask = []
toggle.toolTip = "Pause or resume local analysis (D). The camera stays on."
toggle.isEnabled = false
root.addSubview(toggle)
window.delegate = live
window.isReleasedWhenClosed = false
app.setActivationPolicy(.regular)
let menu = NSMenu()
let item = menu.addItem(withTitle:"Bori",action:nil,keyEquivalent:"")
item.submenu = NSMenu()
item.submenu!.addItem(withTitle:"Quit Bori",action:#selector(NSApplication.terminate(_:)),keyEquivalent:"q")
app.mainMenu = menu
window.center()
window.makeKeyAndOrderFront(nil)
app.activate(ignoringOtherApps:true)
status("Waiting for macOS camera permission…")
AVCaptureDevice.requestAccess(for:.video) { ok in
    DispatchQueue.main.async {
        if ok {live.start()} else {status("Allow this app in System Settings > Privacy & Security > Camera")}
    }
}
app.run()
