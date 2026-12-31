package org.bori.performance;

import android.media.AudioFormat;
import android.media.AudioRecord;
import android.media.MediaRecorder;
import android.os.SystemClock;
import org.json.JSONArray;
import org.json.JSONObject;
import org.vosk.Model;
import org.vosk.Recognizer;
import java.io.*;
import java.util.Arrays;
import java.util.concurrent.*;
import java.util.zip.*;

final class OfflineVoice {
    private final ExecutorService worker=Executors.newSingleThreadExecutor();
    private final Pilot owner;
    private Model model;
    private volatile int pending;
    private static final String[] COMMANDS={
        "sit","sit down","stand","stand up","shake","shake hands","dance","beg","jump","look up",
        "play dead","turn around","track ball","leave ball","place ball","hello","morning","mute",
        "sound on","rest eyes","wake eyes","go forward","forward","back","go back","turn left",
        "turn right","slide left","slide right","look around","rest","rise","stop","[unk]"
    };
    OfflineVoice(Pilot owner){this.owner=owner;}
    private void load() throws Exception {
        if(model!=null)return;
        File base=owner.getNoBackupFilesDir();
        File dir=new File(base,"vosk-model-small-en-us-0.15");
        File ready=new File(dir,".complete");
        if(!ready.exists()){
            try(ZipInputStream zip=new ZipInputStream(new BufferedInputStream(owner.getAssets().open("english.zip")))){
                byte[] buf=new byte[65536];
                ZipEntry entry;
                while((entry=zip.getNextEntry())!=null){
                    if(entry.isDirectory())continue;
                    File file=new File(base,entry.getName());
                    if(!file.getCanonicalPath().startsWith(dir.getCanonicalPath()+File.separator))throw new IOException();
                    file.getParentFile().mkdirs();
                    try(OutputStream out=new BufferedOutputStream(new FileOutputStream(file))){
                        int count;
                        while((count=zip.read(buf))!=-1)out.write(buf,0,count);
                    }
                }
            }
            if(!new File(dir,"am/final.mdl").isFile())throw new IOException();
            ready.createNewFile();
        }
        model=new Model(dir.getPath());
    }
    private String decode(String json) throws Exception {
        JSONObject result=new JSONObject(json);
        String text=result.optString("text","").trim();
        if(text.contains("[unk]")||!Arrays.asList(COMMANDS).contains(text))return "";
        JSONArray words=result.optJSONArray("result");
        if(words==null||words.length()==0)return "";
        for(int i=0;i<words.length();i++)if(words.getJSONObject(i).optDouble("conf",0)<.72)return "";
        return text;
    }
    private String capture(int id) throws Exception {
        int rate=16000;
        int min=AudioRecord.getMinBufferSize(rate,AudioFormat.CHANNEL_IN_MONO,AudioFormat.ENCODING_PCM_16BIT);
        if(min<=0)throw new IOException();
        try(Recognizer rec=new Recognizer(model,rate,new JSONArray(Arrays.asList(COMMANDS)).toString())){
            rec.setWords(true);
            AudioRecord mic=new AudioRecord(MediaRecorder.AudioSource.VOICE_RECOGNITION,rate,
                AudioFormat.CHANNEL_IN_MONO,AudioFormat.ENCODING_PCM_16BIT,Math.max(min*2,8192));
            try{
                if(pending!=id)return "";
                mic.startRecording();
                if(mic.getRecordingState()!=AudioRecord.RECORDSTATE_RECORDING)throw new IOException();
                owner.runOnUiThread(()->owner.voiceReady(id));
                long end=SystemClock.elapsedRealtime()+6000;
                short[] pcm=new short[800];
                while(pending==id && SystemClock.elapsedRealtime()<end){
                    int count=mic.read(pcm,0,pcm.length);
                    if(count<0)throw new IOException();
                    if(rec.acceptWaveForm(pcm,count)){
                        String json=rec.getResult();
                        if(!new JSONObject(json).optString("text","").isEmpty())return decode(json);
                    }
                }
                return pending==id?decode(rec.getFinalResult()):"";
            }finally{
                if(mic.getRecordingState()==AudioRecord.RECORDSTATE_RECORDING)mic.stop();
                mic.release();
            }
        }
    }
    void start(int id){
        pending=id;
        worker.execute(()->{
            String phrase="",error="";
            try{
                load();
                if(pending!=id)return;
                phrase=capture(id);
                if(phrase.isEmpty())error="No clear command · Tap to retry";
            }catch(Exception|LinkageError e){
                error=model==null?"Offline model unavailable · Check storage":"Microphone unavailable · Check permission";
            }
            final String result=phrase,notice=error;
            if(pending==id)owner.runOnUiThread(()->owner.voiceResult(id,result,notice));
        });
    }
    void cancel(){pending=0;}
    void close(){
        cancel();
        worker.execute(()->{if(model!=null)model.close();});
        worker.shutdown();
    }
}
