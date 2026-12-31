package org.bori.performance;
import java.net.*;
import java.nio.charset.StandardCharsets;
import java.security.*;
import java.util.*;
import javax.crypto.Mac;
import javax.crypto.spec.SecretKeySpec;

final class Discovery {
    static String find(String known, String key) {
        try (DatagramSocket socket = new DatagramSocket()) {
            byte[] data = new byte[32];
            new SecureRandom().nextBytes(data);
            System.arraycopy("Bori-v1:".getBytes(StandardCharsets.US_ASCII),0,data,0,8);
            Mac mac=Mac.getInstance("HmacSHA256");
            mac.init(new SecretKeySpec(key.getBytes(StandardCharsets.US_ASCII),"HmacSHA256"));
            socket.setBroadcast(true);
            Set<InetAddress> destinations = new LinkedHashSet<>();
            destinations.add(InetAddress.getByName(known));
            destinations.add(InetAddress.getByName("255.255.255.255"));
            for(NetworkInterface nic : Collections.list(NetworkInterface.getNetworkInterfaces())){
                if(!nic.isUp() || nic.isLoopback() || nic.isPointToPoint()) continue;
                for(InterfaceAddress addr : nic.getInterfaceAddresses())
                    if(addr.getBroadcast()!=null && addr.getAddress().isSiteLocalAddress())
                        destinations.add(addr.getBroadcast());
            }
            for(InetAddress dest:destinations){
                try{socket.send(new DatagramPacket(data,data.length,dest,8092));}
                catch(java.io.IOException ignored){}
            }
            long until=System.nanoTime()+450000000L;
            socket.setSoTimeout(450);
            while(System.nanoTime()<until){
                byte[] response=new byte[33];
                DatagramPacket packet=new DatagramPacket(response,response.length);
                socket.receive(packet);
                if(packet.getLength()!=32 || !packet.getAddress().isSiteLocalAddress())continue;
                String ip=packet.getAddress().getHostAddress();
                mac.update(data);
                byte[] expected=mac.doFinal(ip.getBytes(StandardCharsets.US_ASCII));
                if(MessageDigest.isEqual(expected,Arrays.copyOf(response,32)))return ip;
            }
        } catch(Exception unavailable){}
        return "";
    }
}
