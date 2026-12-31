package org.bori.performance;

import android.app.Activity;
import android.content.Intent;

import android.net.Uri;
import android.os.Bundle;
import android.view.WindowInsets;
import android.webkit.*;
import android.widget.Toast;
import android.widget.FrameLayout;
import java.io.*;
import java.net.InetAddress;

public final class Pilot extends Activity {
    private final OfflineVoice offline=new OfflineVoice(this);
    private int requestId;

    private void finishSpeech(String phrase, String notice) {
        int id=requestId;
        requestId=0;
        offline.cancel();
        if(id!=0) view.evaluateJavascript("window.boriSpeech && window.boriSpeech("+id+","+
            org.json.JSONObject.quote(phrase)+","+org.json.JSONObject.quote(notice)+")",null);
    }

    private void listen(int id){
        if(requestId!=0)finishSpeech("","Canceled");
        requestId=id;
        if(checkSelfPermission(android.Manifest.permission.RECORD_AUDIO)!=android.content.pm.PackageManager.PERMISSION_GRANTED){
            requestPermissions(new String[]{android.Manifest.permission.RECORD_AUDIO}, 71);
            return;
        }
        offline.start(id);
    }

    void voiceReady(int id){
        if(requestId==id)view.evaluateJavascript("window.voiceReady && window.voiceReady("+id+")",null);
    }
    void voiceResult(int id,String phrase,String error){
        if(requestId==id)finishSpeech(phrase,error);
    }

    @Override public void onRequestPermissionsResult(int code,String[] permissions,int[] results){
        super.onRequestPermissionsResult(code,permissions,results);
        if(code==72){
            if(results.length>0 && results[0]==android.content.pm.PackageManager.PERMISSION_GRANTED)
                openScanner();
            else Toast.makeText(this,"Allow camera access to scan Bori codes.",Toast.LENGTH_LONG).show();
        }
        if(code==71){
            boolean ok=results.length>0&&results[0]==android.content.pm.PackageManager.PERMISSION_GRANTED;
            finishSpeech("","");
            Toast.makeText(this,ok?"Microphone ready. Tap Enable, then the mic.":"Allow microphone access in Android settings.",Toast.LENGTH_LONG).show();
        }
    }
    private boolean scanUpdate;
    private void openScanner(){
        startActivityForResult(new Intent(this,Scanner.class).putExtra("update",scanUpdate),scanUpdate?74:73);
    }
    @Override protected void onActivityResult(int request,int result,Intent data){
        super.onActivityResult(request,result,data);
        if(request==74 && result==RESULT_OK && data!=null && Update.valid(data.getData())){
            startActivity(new Intent(this,Update.class).setData(data.getData()));
            return;
        }
        if(request==73 && result==RESULT_OK && data!=null && data.getData()!=null && valid(data.getData())){
            // Force a new document even when only the pairing fragment changed.
            Uri scanned=data.getData();
            Uri current=Uri.parse(view.getUrl()==null?PREVIEW:view.getUrl());
            if (scanned.getAuthority().equals(current.getAuthority())) {
                view.evaluateJavascript("location.hash="+org.json.JSONObject.quote(scanned.getFragment())+";location.reload()", null);
            } else {
                openController(scanned.toString());
            }
        }
    }
    private WebView view;
    private volatile String host = "127.0.0.1";

    static boolean valid(Uri url) {
        if (!url.toString().matches("http://[0-9.]+:(8090|8092)/#[A-Za-z0-9_-]{16,128}")) return false;
        String ip = url.getHost(), key = url.getFragment();
        if (ip == null || !ip.matches("[0-9]{1,3}(\\.[0-9]{1,3}){3}") ||
            !"http".equals(url.getScheme()) || (url.getPort()!=8090 && url.getPort()!=8092) ||
            url.getUserInfo()!=null || !"/".equals(url.getPath()) || url.getQuery()!=null ||
            key==null || !key.matches("[A-Za-z0-9_-]{16,128}")) return false;
        try {return InetAddress.getByName(ip).isSiteLocalAddress();}
        catch (IOException e) {return false;}
    }

    private static final String PREVIEW = "http://127.0.0.1:8090/";

    private void openController(String link) {
        Uri uri = Uri.parse(link);
        if (!valid(uri)) uri = Uri.parse(PREVIEW);
        host = uri.getHost();
        view.loadUrl(uri.toString());
    }

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        view = new WebView(this);
        view.setBackgroundColor(0xff111315);
        // Resize the actual browser viewport, including after rotation and keyboard changes.
        FrameLayout safeArea = new FrameLayout(this);
        safeArea.setBackgroundColor(0xff111315);
        safeArea.addView(view, new FrameLayout.LayoutParams(-1, -1));
        if (android.os.Build.VERSION.SDK_INT >= 30) {
            getWindow().setDecorFitsSystemWindows(false);
            safeArea.setOnApplyWindowInsetsListener((v,insets) -> {
                int bars = WindowInsets.Type.systemBars() | WindowInsets.Type.displayCutout();
                android.graphics.Insets b = insets.getInsetsIgnoringVisibility(bars);
                android.graphics.Insets gestures = insets.getInsets(
                    WindowInsets.Type.mandatorySystemGestures() | WindowInsets.Type.ime());
                v.setPadding(Math.max(b.left,gestures.left), Math.max(b.top,gestures.top),
                             Math.max(b.right,gestures.right), Math.max(b.bottom,gestures.bottom));
                return WindowInsets.CONSUMED;
            });
        }
        setContentView(safeArea);
        safeArea.requestApplyInsets();
        WebSettings settings = view.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setAllowFileAccess(false);
        settings.setAllowContentAccess(false);
        settings.setSaveFormData(false);
        settings.setCacheMode(WebSettings.LOAD_NO_CACHE);
        final android.content.SharedPreferences prefs = getSharedPreferences("pairing", MODE_PRIVATE);
        view.setWebViewClient(new WebViewClient(){
            @Override public boolean shouldOverrideUrlLoading(WebView v,WebResourceRequest r){
                String cmd=r.getUrl().toString();
                if(r.isForMainFrame() && cmd.matches("bori:listen/[0-9]{1,9}")){
                    listen(Integer.parseInt(cmd.substring(cmd.lastIndexOf('/')+1)));
                    return true;
                }
                if(r.isForMainFrame() && ("bori:scan".equals(cmd)||"bori:update".equals(cmd))){
                    scanUpdate="bori:update".equals(cmd);
                    if(checkSelfPermission(android.Manifest.permission.CAMERA)!=android.content.pm.PackageManager.PERMISSION_GRANTED)
                        requestPermissions(new String[]{android.Manifest.permission.CAMERA},72);
                    else openScanner();
                    return true;
                }
                if("bori:cancel".equals(cmd)){finishSpeech("","");return true;}
                if (r.isForMainFrame() && "bori:forget".equals(r.getUrl().toString())) {
                    prefs.edit().clear().apply();
                    openController(PREVIEW);
                    return true;
                }
                if(!r.isForMainFrame() || !valid(r.getUrl())){
                    Toast.makeText(Pilot.this,"Paste the private Bori link including its pairing code",Toast.LENGTH_LONG).show();
                    return true;
                }
                host=r.getUrl().getHost();
                return false;
            }
            @Override public WebResourceResponse shouldInterceptRequest(WebView v,WebResourceRequest r){
                Uri u=r.getUrl();
                if("http".equals(u.getScheme()) && host.equals(u.getHost()) && (u.getPort()==8090 || u.getPort()==8092)){
                    if(("/pilot".equals(u.getPath()) || "/frame".equals(u.getPath()) || "/off".equals(u.getPath())) && "POST".equals(r.getMethod()) && !"127.0.0.1".equals(host)) return null;
                    String path=u.getPath();
                    // The bundled page confirms pairing only after receiving simulator state.
                    if (("/remember".equals(path) || "/discover".equals(path)) && "POST".equals(r.getMethod())) {
                        String key = r.getRequestHeaders().get("X-Bori");
                        for (String name : r.getRequestHeaders().keySet())
                            if ("X-Bori".equalsIgnoreCase(name)) key = r.getRequestHeaders().get(name);
                        Uri paired = Uri.parse("http://"+u.getHost()+":"+u.getPort()+"/#"+key);
                        if ("/discover".equals(path)) {
                            String found = valid(paired) ? Discovery.find(u.getHost(), key) : "";
                            return new WebResourceResponse("text/plain","UTF-8",new ByteArrayInputStream(found.getBytes(java.nio.charset.StandardCharsets.US_ASCII)));
                        }
                        if (valid(paired)) prefs.edit().putString("url",paired.toString()).apply();
                        return new WebResourceResponse("text/plain","UTF-8",new ByteArrayInputStream(new byte[0]));
                    }
                    String file="/model.js".equals(path)?"model.js":"/bori.mesh".equals(path)?"bori.mesh":"/".equals(path)?"index.html":"/control.js".equals(path)?"control.js":"/icon-192.png".equals(path)?"icon-192.png":null;
                    if(file!=null)try{
                        String type=file.endsWith("mesh")?"application/octet-stream":file.endsWith("html")?"text/html":file.endsWith("js")?"application/javascript":"image/png";
                        return new WebResourceResponse(type,"UTF-8",getAssets().open(file));
                    }catch(IOException ignored){}
                }
                return new WebResourceResponse("text/plain","UTF-8",new ByteArrayInputStream(new byte[0]));
            }
        });
        openController(prefs.getString("url", PREVIEW));
    }
    @Override protected void onPause(){
        view.evaluateJavascript("if(typeof lock==='function')lock()",null);
        finishSpeech("","");
        view.onPause();
        super.onPause();
    }
    @Override protected void onResume(){super.onResume();view.onResume();}
    @Override protected void onDestroy(){offline.close();view.destroy();super.onDestroy();}
}
