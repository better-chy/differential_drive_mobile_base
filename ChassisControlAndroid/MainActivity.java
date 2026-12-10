package cn.chassis.usb;

import android.app.*;
import android.content.*;
import android.hardware.usb.*;
import android.os.*;
import android.util.Base64;
import android.view.WindowManager;
import android.webkit.*;
import android.widget.Toast;
import com.hoho.android.usbserial.driver.*;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import org.json.JSONObject;

public final class MainActivity extends Activity {
    private static final String ORIGIN = "https://chassis.invalid/";
    private static final String PERMISSION = "cn.chassis.usb.USB_PERMISSION";
    private WebView web;
    private UsbManager manager;
    private volatile boolean destroyed;
    private int session, request, portIndex;
    private UsbDevice pending, device, authorized;
    private boolean foreground;
    private UsbSerialPort port;
    private byte[] export;

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        manager = (UsbManager)getSystemService(USB_SERVICE);
        IntentFilter filter = new IntentFilter(PERMISSION);
        filter.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        if (Build.VERSION.SDK_INT >= 33) registerReceiver(receiver, filter, RECEIVER_NOT_EXPORTED);
        else registerReceiver(receiver, filter);
        web = new WebView(this);
        setContentView(web);
        if (Build.VERSION.SDK_INT >= 35) web.setOnApplyWindowInsetsListener((v, insets) -> {
            android.graphics.Insets bars = insets.getInsets(android.view.WindowInsets.Type.systemBars() | android.view.WindowInsets.Type.displayCutout());
            v.setPadding(bars.left, bars.top, bars.right, bars.bottom);
            return insets;
        });
        WebSettings settings = web.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setUseWideViewPort(true);
        settings.setAllowFileAccess(false);
        settings.setAllowContentAccess(false);
        web.setWebViewClient(new WebViewClient() {
            @Override public boolean shouldOverrideUrlLoading(WebView v, WebResourceRequest r) { return true; }
            @Override public WebResourceResponse shouldInterceptRequest(WebView v, WebResourceRequest r) {
                String url = r.getUrl().toString();
                for (String name : new String[]{"index.html","imu.js","usb.js"}) {
                    if (url.equals(ORIGIN + name)) try {
                        return new WebResourceResponse(name.endsWith(".js") ? "application/javascript" : "text/html",
                                "utf-8", getAssets().open(name));
                    } catch (IOException ignored) { break; }
                }
                return new WebResourceResponse("text/plain","utf-8",new ByteArrayInputStream(new byte[0]));
            }
        });
        web.addJavascriptInterface(new Bridge(), "UsbHost");
        web.loadUrl(ORIGIN + "index.html");
    }

    private void event(int id, String kind, String data) {
        runOnUiThread(() -> {
            if (!destroyed) web.evaluateJavascript("window.onChassisUsb(" + id + "," +
                    JSONObject.quote(kind) + "," + JSONObject.quote(data) + ")", null);
        });
    }

    private final BroadcastReceiver receiver = new BroadcastReceiver() {
        @Override public void onReceive(Context context, Intent intent) {
            UsbDevice found = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
            if (found == null) return;
            if (PERMISSION.equals(intent.getAction()) && found.equals(pending)
                    && intent.getIntExtra("request", -1) == request) {
                pending = null;
                if (manager.hasPermission(found) && foreground) attach(request, found);
                else if (manager.hasPermission(found)) authorized = found;
                else event(request, "error", "未获得 USB 访问权限");
            } else if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(intent.getAction())) {
                if (found.equals(pending)) { pending = null; event(request,"error","设备已拔出"); }
                synchronized (MainActivity.this) {
                    if (found.equals(device)) disconnect(session, "USB 设备已拔出");
                }
            }
        }
    };

    private void choose(int id) {
        if (!foreground) { event(id,"error","请返回前台后连接"); return; }
        request = id;
        List<UsbSerialPort> ports = new ArrayList<>();
        for (UsbSerialDriver driver : UsbSerialProber.getDefaultProber().findAllDrivers(manager))
            ports.addAll(driver.getPorts());
        if (ports.isEmpty()) {
            List<String> seen = new ArrayList<>();
            for (UsbDevice item : manager.getDeviceList().values()) seen.add(usbId(item));
            event(id, "error", seen.isEmpty() ? "手机未枚举到 USB 设备，请检查扩展坞的数据口及 OTG 连接"
                    : "已发现 USB 设备，但未匹配到串口：" + String.join("、", seen));
            return;
        }
        if (ports.size() == 1) { permission(id,ports.get(0)); return; }
        String[] names = new String[ports.size()];
        for (int i=0; i<names.length; i++) names[i] = portLabel(ports.get(i));
        new AlertDialog.Builder(this).setTitle("选择 USB 串口").setItems(names,(d,i) -> permission(id,ports.get(i)))
                .setOnCancelListener(d -> event(id,"error","已取消选择")).show();
    }

    private static String usbId(UsbDevice device) {
        return String.format(Locale.ROOT,"%04X:%04X",device.getVendorId(),device.getProductId());
    }

    private static String portLabel(UsbSerialPort selected) {
        UsbDevice d = selected.getDevice();
        String product = d.getProductName();
        return (product == null ? "USB 串口" : product) + " · " + usbId(d)
                + (selected.getDriver().getPorts().size() > 1 ? " · 端口 " + (selected.getPortNumber()+1) : "");
    }

    private void permission(int id, UsbSerialPort selected) {
        UsbDevice found = selected.getDevice();
        portIndex = selected.getPortNumber();
        if (manager.hasPermission(found)) { attach(id,found); return; }
        pending = found;
        Intent reply = new Intent(PERMISSION).setPackage(getPackageName()).putExtra("request",id);
        int flags = PendingIntent.FLAG_ONE_SHOT | (Build.VERSION.SDK_INT >= 31 ? PendingIntent.FLAG_MUTABLE : 0);
        manager.requestPermission(found, PendingIntent.getBroadcast(this,id,reply,flags));
    }

    private synchronized void attach(int id, UsbDevice found) {
        if (destroyed || request != id) return;
        UsbDeviceConnection connection = null;
        UsbSerialPort candidate = null;
        try {
            connection = manager.openDevice(found);
            if (connection == null) throw new IOException("无法打开 USB 设备");
            UsbSerialDriver driver = UsbSerialProber.getDefaultProber().probeDevice(found);
            if (driver == null) throw new IOException("设备已变更，请重新连接");
            for (UsbSerialPort available : driver.getPorts()) {
                if (available.getPortNumber() == portIndex) { candidate = available; break; }
            }
            if (candidate == null) throw new IOException("选择的 USB 串口已消失");
            candidate.open(connection);
            candidate.setParameters(115200,8,UsbSerialPort.STOPBITS_1,UsbSerialPort.PARITY_NONE);
            port = candidate; device = found; session = id;
            getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
            event(id,"open",portLabel(candidate));
            final UsbSerialPort opened = port;
            new Thread(() -> read(id,opened),"usb-serial-read").start();
        } catch (Exception ex) {
            if (candidate != null) try {candidate.close();} catch (Exception ignored) {}
            if (connection != null) connection.close();
            event(id,"error","串口打开失败 " + ex.getMessage());
        }
    }

    private void read(int id, UsbSerialPort opened) {
        byte[] bytes = new byte[4096];
        try {
            while (true) {
                synchronized (this) { if (port != opened) return; }
                int n = opened.read(bytes,100);
                if (n > 0) event(id,"data",Base64.encodeToString(bytes,0,n,Base64.NO_WRAP));
            }
        } catch (Exception ex) { disconnect(id,"串口读取中断"); }
    }

    private synchronized void disconnect(int id, String reason) {
        if (port == null || id != session) return;
        UsbSerialPort closing = port;
        port = null; device = null;
        try {closing.write("STP\r\n".getBytes(StandardCharsets.US_ASCII),100);} catch (Exception ignored) {}
        try {closing.close();} catch (Exception ignored) {}
        runOnUiThread(() -> getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON));
        if (reason != null) event(id,"error",reason);
    }

    private final class Bridge {
        @JavascriptInterface public void open(int id) { runOnUiThread(() -> choose(id)); }
        @JavascriptInterface public String write(int id,String text) {
            synchronized (MainActivity.this) {
                if (port == null || id != session) return "串口已关闭";
                try {port.write(text.getBytes(StandardCharsets.US_ASCII),150); return "";}
                catch (Exception ex) {disconnect(id,"串口写入中断"); return "串口写入中断";}
            }
        }
        @JavascriptInterface public void close(int id) {disconnect(id,null);}
        @JavascriptInterface public void exportLog(String text) {
            runOnUiThread(() -> {
                export = text.getBytes(StandardCharsets.UTF_8);
                startActivityForResult(new Intent(Intent.ACTION_CREATE_DOCUMENT).setType("text/plain")
                        .addCategory(Intent.CATEGORY_OPENABLE).putExtra(Intent.EXTRA_TITLE,"chassis-log.txt"),1);
            });
        }
    }

    @Override protected void onActivityResult(int code,int result,Intent data) {
        super.onActivityResult(code,result,data);
        if (code != 1 || export == null) return;
        try {
            if (result == RESULT_OK && data != null && data.getData()!=null)
                try (OutputStream out = getContentResolver().openOutputStream(data.getData())) {out.write(export);}
        } catch (Exception ex) {Toast.makeText(this,"日志保存失败",Toast.LENGTH_SHORT).show();}
        finally {export = null;}
    }

    @Override protected void onResume() {
        super.onResume();
        foreground = true;
        if (authorized != null) {
            UsbDevice found = authorized;
            authorized = null;
            attach(request, found);
        }
    }
    @Override protected void onPause() {
        foreground = false;
        disconnect(session,"应用离开前台，已断开串口");
        super.onPause();
    }
    @Override protected void onDestroy() {
        destroyed = true;
        disconnect(session,null);
        unregisterReceiver(receiver);
        web.destroy();
        super.onDestroy();
    }
}
