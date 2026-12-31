package org.bori.performance;

import android.app.Activity;
import android.content.Intent;
import android.hardware.Camera;
import android.net.Uri;
import android.os.Bundle;
import android.view.*;
import android.widget.*;
import com.google.zxing.*;
import com.google.zxing.common.HybridBinarizer;
import com.google.zxing.qrcode.QRCodeReader;
import java.util.*;
import java.util.concurrent.*;

@SuppressWarnings("deprecation")
public final class Scanner extends Activity implements SurfaceHolder.Callback {
    private final ExecutorService worker=Executors.newSingleThreadExecutor();
    private SurfaceView preview;
    private Camera camera;
    private TextView hint;
    private boolean active,ready,update;

    @Override public void onCreate(Bundle state){
        super.onCreate(state);
        update=getIntent().getBooleanExtra("update",false);
        FrameLayout root=new FrameLayout(this);
        root.setBackgroundColor(0xff101214);
        root.setFitsSystemWindows(true);
        preview=new SurfaceView(this);
        preview.getHolder().addCallback(this);
        root.addView(preview,new FrameLayout.LayoutParams(-1,-1,Gravity.CENTER));
        hint=new TextView(this);
        hint.setText(update?"Scan a Bori update QR code":"Center the Bori pairing QR code");
        hint.setTextColor(0xffffffff);
        hint.setTextSize(18);
        hint.setGravity(Gravity.CENTER);
        hint.setPadding(20,60,20,32);
        hint.setBackgroundColor(0xcc111315);
        root.addView(hint,new FrameLayout.LayoutParams(-1,-2,Gravity.TOP));
        Button back=new Button(this);
        back.setText("Cancel");
        back.setOnClickListener(v->finish());
        FrameLayout.LayoutParams params=new FrameLayout.LayoutParams(-2,-2,Gravity.CENTER_HORIZONTAL|Gravity.BOTTOM);
        params.bottomMargin=(int)(42*getResources().getDisplayMetrics().density);
        root.addView(back,params);
        setContentView(root);
    }
    public void surfaceCreated(SurfaceHolder h){ready=true;open();}
    public void surfaceChanged(SurfaceHolder h,int f,int w,int height){}
    public void surfaceDestroyed(SurfaceHolder h){ready=false;close();}
    @Override protected void onResume(){super.onResume();active=true;open();}
    @Override protected void onPause(){active=false;close();super.onPause();}
    @Override protected void onDestroy(){worker.shutdownNow();super.onDestroy();}
    private void close(){
        if(camera!=null){
            camera.setPreviewCallback(null);
            camera.stopPreview();
            camera.release();
            camera=null;
        }
    }
    private void open(){
        if(!ready||!active||camera!=null)return;
        try{
            Camera.CameraInfo info=new Camera.CameraInfo();
            int id=0;
            for(;id<Camera.getNumberOfCameras();id++){
                Camera.getCameraInfo(id,info);
                if(info.facing==Camera.CameraInfo.CAMERA_FACING_BACK)break;
            }
            camera=Camera.open(id);
            Camera.Parameters p=camera.getParameters();
            Camera.Size size=Collections.min(p.getSupportedPreviewSizes(),
                Comparator.comparingInt(s->Math.abs(s.width-1280)+Math.abs(s.height-720)));
            p.setPreviewSize(size.width,size.height);
            p.setPreviewFormat(android.graphics.ImageFormat.NV21);
            if(p.getSupportedFocusModes().contains(Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE))
                p.setFocusMode(Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE);
            camera.setParameters(p);
            int angle=(info.orientation-90*getWindowManager().getDefaultDisplay().getRotation()+360)%360;
            camera.setDisplayOrientation(angle);
            int w=angle%180==0?size.width:size.height, h=angle%180==0?size.height:size.width;
            View root=(View)preview.getParent();
            float scale=Math.min(root.getWidth()/(float)w,root.getHeight()/(float)h);
            preview.setLayoutParams(new FrameLayout.LayoutParams(Math.round(w*scale),Math.round(h*scale),Gravity.CENTER));
            camera.setPreviewDisplay(preview.getHolder());
            camera.startPreview();
            scan(camera,size.width,size.height);
        }catch(Exception failure){
            close();
            hint.setText("Camera unavailable. Cancel and paste the pairing link.");
        }
    }
    private void scan(Camera source,int w,int h){
        if(source!=camera||!active||isFinishing())return;
        source.setOneShotPreviewCallback((bytes,c)->{
            if(c!=camera||bytes==null||worker.isShutdown())return;
            worker.execute(()->{
                String text=null;
                try{
                    PlanarYUVLuminanceSource y=new PlanarYUVLuminanceSource(bytes,w,h,0,0,w,h,false);
                    text=new QRCodeReader().decode(new BinaryBitmap(new HybridBinarizer(y))).getText();
                }catch(ReaderException|RuntimeException ignored){}
                final String result=text;
                runOnUiThread(()->{
                    if(c!=camera||!active||isFinishing())return;
                    if(result!=null&&(update?Update.valid(Uri.parse(result)):Pilot.valid(Uri.parse(result)))){
                        setResult(RESULT_OK,new Intent().setData(Uri.parse(result)));
                        finish();
                    }else{
                        if(result!=null)hint.setText(update?"Use a Bori update QR code":"Use a Bori pairing QR code");
                        preview.postDelayed(()->scan(c,w,h),100);
                    }
                });
            });
        });
    }
}
