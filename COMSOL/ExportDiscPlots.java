import com.comsol.model.*;
import com.comsol.model.util.*;
import java.nio.file.Path;

public class ExportDiscPlots {
    private static final Path WORK = Path.of("__RUN_DIRECTORY__");

    public static void main(String[] args) throws Exception {
        String[] systems = {"A", "B"};
        double maxTemperature = 20;
        for (String system : systems) {
            Model m = ModelUtil.load("Preview_" + system, file(system).toString());
            double[][] rows = m.result().table("tblReadout").getReal();
            for (double[] row : rows) {
                maxTemperature = Math.max(maxTemperature, 20 + Math.max(row[4], row[5]));
            }
        }
        double upper = 5*Math.ceil(maxTemperature/5);
        for (String system : systems) {
            Model m = ModelUtil.model("Preview_" + system);
            var plot = m.result("pg1");
            var vol = plot.feature("vol1");
            vol.set("unit", "degC");
            vol.set("rangecoloractive", true);
            vol.set("rangecolormin", 20);
            vol.set("rangecolormax", upper);
            plot.run();
            m.save(file(system).toString());
            m.result().export().create("png", "pg1", "Image");
            var png = m.result().export("png");
            png.set("unit", "px");
            png.set("width", 880);
            png.set("height", 640);
            png.set("zoomextents", "on");
            png.set("options3d", "on");
            png.set("logo3d", "off");
            png.set("grid", "off");
            png.set("pngfilename", WORK.resolve(system + "_FL_COMSOL_Temperature.png").toString());
            png.run();
            System.out.println("EXPORTED " + system + " scale 20 to " + upper + " degC");
            ModelUtil.remove("Preview_" + system);
        }
    }

    private static Path file(String system) {
        return WORK.resolve("Test2_FL_" + system + "_Thermal.mph");
    }
}
