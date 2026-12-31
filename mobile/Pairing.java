import com.google.zxing.*;
import com.google.zxing.common.*;
import com.google.zxing.qrcode.*;
import javax.imageio.ImageIO;
import java.awt.image.BufferedImage;
import java.awt.image.DataBufferByte;
import java.io.*;
import java.nio.charset.StandardCharsets;

class Pairing {
    public static void main(String[] args) throws Exception {
        String url = new String(System.in.readAllBytes(), StandardCharsets.US_ASCII).trim();
        BitMatrix bits = new QRCodeWriter().encode(url,BarcodeFormat.QR_CODE,420,420);
        BufferedImage image = new BufferedImage(420,420,BufferedImage.TYPE_BYTE_GRAY);
        for(int y=0;y<420;y++)for(int x=0;x<420;x++)
            image.setRGB(x,y,bits.get(x,y)?0xff000000:0xffffffff);
        ByteArrayOutputStream png=new ByteArrayOutputStream();
        ImageIO.write(image,"png",png);
        BufferedImage check=ImageIO.read(new ByteArrayInputStream(png.toByteArray()));
        byte[] pixels=((DataBufferByte)check.getRaster().getDataBuffer()).getData();
        PlanarYUVLuminanceSource src=new PlanarYUVLuminanceSource(pixels,420,420,0,0,420,420,false);
        String decoded=new QRCodeReader().decode(new BinaryBitmap(new HybridBinarizer(src))).getText();
        if(!decoded.equals(url))throw new IOException("QR validation failed");
        png.writeTo(System.out);
    }
}
