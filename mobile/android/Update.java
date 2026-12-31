package org.bori.performance;

import android.app.*;
import android.content.*;
import android.content.pm.*;
import android.net.Uri;
import android.os.Bundle;
import android.provider.Settings;
import android.widget.*;
import java.io.*;
import java.net.*;
import java.util.Arrays;

@SuppressWarnings("deprecation")
public final class Update extends Activity {
    private TextView label;
    private volatile boolean closed;
    private boolean awaitingPermission;
    private File apk;
    private String version;
    static boolean valid(Uri u){
        if(u==null||!u.toString().matches("http://[0-9]{1,3}(\\.[0-9]{1,3}){3}:8091/Bori(-[0-9]+(\\.[0-9]+)*)?\\.apk"))return false;
        try{return InetAddress.getByName(u.getHost()).isSiteLocalAddress();}
        catch(IOException bad){return false;}
    }
    @Override protected void onCreate(Bundle state){
        super.onCreate(state);
        Uri link=getIntent().getData();
        if(!valid(link)){finish();return;}
        apk=new File(getCacheDir(),"verified-update.apk");
        LinearLayout box=new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        box.setGravity(android.view.Gravity.CENTER);
        box.setPadding(50,60,50,60);
        label=new TextView(this);label.setTextSize(19);label.setText("Checking Bori update…");
        box.addView(label);
        Button back=new Button(this);back.setText("Back to Bori");
        back.setOnClickListener(v->finish());box.addView(back);
        setContentView(box);
        new Thread(()->download(link.toString()),"bori-update").start();
    }
    private void message(String text){runOnUiThread(()->{if(!closed)label.setText(text);});}
    private void download(String url){
        HttpURLConnection http=null;
        File temp=null;
        try{
            temp=File.createTempFile("bori-",".apk",getCacheDir());
            http=(HttpURLConnection)new URL(url).openConnection();
            http.setConnectTimeout(5000);http.setReadTimeout(10000);
            http.setInstanceFollowRedirects(false);http.setUseCaches(false);
            if(http.getResponseCode()!=200)throw new IOException();
            long size=http.getContentLengthLong(),total=0;
            if(size<1||size>180L*1024*1024)throw new IOException();
            try(InputStream stream=http.getInputStream(); FileOutputStream file=new FileOutputStream(temp)){
                byte[] b=new byte[65536];int count,last=-1;
                while((count=stream.read(b))!=-1){
                    if(closed||isFinishing())return;
                    total+=count;
                    if(total>size)throw new IOException();
                    file.write(b,0,count);
                    int percent=(int)(total*100/size);
                    if(percent!=last){last=percent;message("Downloading Bori · "+percent+"%");}
                }
            }
            if(size!=total)throw new IOException();
            message("Verifying Bori signature…");
            PackageManager pm=getPackageManager();
            int flags=android.os.Build.VERSION.SDK_INT>=28?PackageManager.GET_SIGNING_CERTIFICATES:PackageManager.GET_SIGNATURES;
            PackageInfo next=pm.getPackageArchiveInfo(temp.getPath(),flags);
            PackageInfo current=pm.getPackageInfo(getPackageName(),flags);
            if(next==null||!getPackageName().equals(next.packageName)||!sameSigner(next,current)){
                message("Update rejected. This is not a signed Bori release.");return;
            }
            long installed=android.os.Build.VERSION.SDK_INT>=28?current.getLongVersionCode():current.versionCode;
            long incoming=android.os.Build.VERSION.SDK_INT>=28?next.getLongVersionCode():next.versionCode;
            if(incoming<=installed){message("Bori "+current.versionName+" is already up to date for this QR.");return;}
            if(closed||isFinishing())return;
            if(!temp.renameTo(apk))throw new IOException();
            version=next.versionName;
            runOnUiThread(()->{
                if(closed||isFinishing())return;
                label.setText("Verified Bori "+version);
                new AlertDialog.Builder(this).setTitle("Update Bori to "+version+"?")
                    .setMessage("Your saved pairing stays on this phone. Android will ask you to confirm.")
                    .setPositiveButton("Continue",(d,i)->install()).setNegativeButton("Cancel",(d,i)->finish()).show();
            });
        }catch(Exception error){message("Could not verify the download. Check the Mac and Wi-Fi, then scan again.");}
        finally{if(http!=null)http.disconnect();if(temp!=null)temp.delete();}
    }
    private boolean sameSigner(PackageInfo a,PackageInfo b){
        Signature[] first=a.signatures,second=b.signatures;
        if(android.os.Build.VERSION.SDK_INT>=28){
            if(a.signingInfo==null||b.signingInfo==null)return false;
            first=a.signingInfo.getApkContentsSigners();second=b.signingInfo.getApkContentsSigners();
        }
        return first!=null&&first.length>0&&Arrays.equals(first,second);
    }
    private void install(){
        try{
            if(!getPackageManager().canRequestPackageInstalls()){
                awaitingPermission=true;
                label.setText("Allow updates from Bori, then return here.");
                startActivityForResult(new Intent(Settings.ACTION_MANAGE_UNKNOWN_APP_SOURCES,Uri.parse("package:"+getPackageName())),81);
                return;
            }
            Intent i=new Intent(Intent.ACTION_VIEW);
            i.setDataAndType(UpdateFile.URI,UpdateFile.MIME);
            i.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
            startActivity(i);
        }catch(RuntimeException e){message("This device cannot launch the Android installer.");}
    }
    @Override protected void onActivityResult(int code,int result,Intent data){
        super.onActivityResult(code,result,data);
        if(code==81&&awaitingPermission){
            awaitingPermission=false;
            if(getPackageManager().canRequestPackageInstalls())install();
            else message("Update permission was not granted.");
        }
    }
    @Override protected void onDestroy(){closed=true;super.onDestroy();}
}
