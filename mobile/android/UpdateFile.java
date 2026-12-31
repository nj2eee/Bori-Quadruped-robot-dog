package org.bori.performance;

import android.content.*;
import android.database.*;
import android.net.Uri;
import android.os.ParcelFileDescriptor;
import android.provider.OpenableColumns;
import java.io.*;

public final class UpdateFile extends ContentProvider {
    static final Uri URI=Uri.parse("content://org.bori.performance.update/Bori.apk");
    static final String MIME="application/vnd.android.package-archive";
    private File file(){return new File(getContext().getCacheDir(),"verified-update.apk");}
    public boolean onCreate(){return true;}
    public String getType(Uri u){return URI.equals(u)?MIME:null;}
    public ParcelFileDescriptor openFile(Uri u,String mode)throws FileNotFoundException{
        if(!URI.equals(u)||!"r".equals(mode))throw new FileNotFoundException();
        return ParcelFileDescriptor.open(file(),ParcelFileDescriptor.MODE_READ_ONLY);
    }
    public Cursor query(Uri u,String[] columns,String selection,String[] values,String sort){
        if(!URI.equals(u))return null;
        if(columns==null)columns=new String[]{OpenableColumns.DISPLAY_NAME,OpenableColumns.SIZE};
        MatrixCursor c=new MatrixCursor(columns);
        MatrixCursor.RowBuilder row=c.newRow();
        for(String col:columns){
            if(OpenableColumns.SIZE.equals(col))row.add(file().length());
            else row.add(OpenableColumns.DISPLAY_NAME.equals(col)?"Bori.apk":null);
        }
        return c;
    }
    public Uri insert(Uri u,ContentValues v){throw new UnsupportedOperationException();}
    public int update(Uri u,ContentValues v,String s,String[] a){throw new UnsupportedOperationException();}
    public int delete(Uri u,String s,String[] a){throw new UnsupportedOperationException();}
}
