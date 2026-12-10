import com.comsol.model.*;
import com.comsol.model.util.*;

import java.nio.file.*;

import java.util.Locale;

/** COMSOL 6.4 Java Batch model. Run beside the two prepared FL input CSVs. */
public class BuildDiscThermal {
    private static final Path LIBRARY = Path.of(
        "C:/Program Files/COMSOL/COMSOL64/Multiphysics/applications",
        "Heat_Transfer_Module/Thermal_Contact_and_Friction/brake_disc.mph");

    public static void main(String[] args) throws Exception {
        for (String system : new String[]{"A", "B"}) {
            build(system);
        }
    }

    private static void interpolation(Model m, Path file) {
        m.func().create("testLoads", "Interpolation");
        var f = m.func("testLoads");
        f.label("Simulink FL Test2 | heat, rotation and clamp force");
        f.set("source", "file");
        f.set("filename", file.toString());
        String[] names = {"P_brake", "omega_w", "F_pad"};
        String[] units = {"W", "rad/s", "N"};
        f.setIndex("argunit", "s", 0);
        for (int i = 0; i < names.length; i++) {
            String column = "col" + (i + 2);
            f.setEntry("columnType", column, "value");
            f.setEntry("funcnames", column, names[i]);
            f.setIndex("fununit", units[i], i);
        }
        f.set("interp", "linear");
        f.set("extrap", "const");
        f.importData();
    }

    private static double[] fieldSeries(Model m, String tag, String type,
                                        int[] entities, String expr, String unit) {
        m.result().numerical().create(tag, type);
        var eval = m.result().numerical(tag);
        eval.set("data", "dset1");
        eval.selection().set(entities);
        eval.set("expr", new String[]{expr});
        eval.set("unit", new String[]{unit});
        return eval.getReal()[0];
    }

    static void build(String system) throws Exception {
        Path work = Path.of("__RUN_DIRECTORY__");

        String filename = filename(system);
        Model m = ModelUtil.load("Test2_" + system, LIBRARY.toString());
        m.modelPath(work.toString());
        m.label(filename);
        m.param().loadFile(work.resolve("run_parameters.txt").toString());
        double endTime = m.param().evaluate("t_end_" + system);
        String stop = String.format(Locale.ROOT, "%.6f", endTime);
        String outputTimes = "range(0,0.02," + stop + ")";
        double outputSteps = endTime/0.02;
        if (Math.abs(outputSteps - Math.rint(outputSteps)) > 1e-8) {
            outputTimes += " " + stop;
        }
        m.comments(String.format(Locale.ROOT, "Test2 FL | %.0f km/h, road mu=%.2f. Thermal prototype.", m.param().evaluate("run_speed_kmh"), m.param().evaluate("road_mu"))
            + " One axial half: 355 mm nominal rotor diameter, 25 mm full envelope represented"
            + " as a solid plate, one 10 mm pad with tutorial outline. Tutorial materials and"
            + " constant contact heat model are engineering assumptions. No wheel rim/hub sink.");
        var c = m.component("comp1");
        m.param().set("R_rotor", "177.5[mm]", "Nominal diameter 355 mm; Model Y 2020-2024 reference");
        m.param().set("z_half", "12.5[mm]", "Axial half of 25 mm rotor envelope; unvented surrogate");
        m.param().set("t_pad", "10[mm]", "Nominal new front-pad friction material thickness");
        m.param().set("T_air", "293.15[K]", "Assumed initial and ambient temperature");
        m.param().set("h_air", "25[W/(m^2*K)]", "Assumed constant external convection");
        m.param().set("t_stop", stop + "[s]", "First standstill flag, relative to pedal input");
        m.param().set("dt_max", "0.02[s]", "Maximum BDF step");
        m.param().set("h_contact", "1500[W/(m^2*K)]", "Assumed equivalent interface conductance");
        m.param().set("h_rad", "3[W/(m^2*K)]", "Linearized ambient radiation");

        interpolation(m, work.resolve(system + "_FL_import.csv"));

        var g = c.geom("geom1");
        g.feature("cyl1").label("Rotor plate, axial half (solid surrogate)");
        g.feature("cyl1").set("r", "R_rotor");
        g.feature("cyl1").set("h", "z_half");
        g.feature("cyl2").label("Rotating center boss (tutorial shape)");
        g.feature("cyl2").set("pos", new String[]{"0", "0", "z_half"});
        g.feature("wp1").label("Pad footprint (tutorial outline)");
        g.feature("wp1").set("quickz", "z_half");
        g.feature("ext1").label("Pad friction material");
        g.feature("ext1").setIndex("distance", "t_pad", 0);
        g.run();
        if (g.getNDomains() != 3 || g.getNBoundaries() != 18) {
            throw new IllegalStateException("Unexpected geometry topology; check inherited selections.");
        }

        var ht = c.physics("ht");
        ht.feature("solidtrm1").label("Rotating rotor and stationary pad");
        ht.feature("solidtrm1").feature("trm1").set("u",
            new String[]{"-y*omega_w(t)/1[rad]", "x*omega_w(t)/1[rad]", "0[m/s]"});
        ht.feature("hf1").label("Ambient cooling | convection and linearized radiation");
        String hUser = java.util.Arrays.stream(ht.feature("hf1").getAllowedPropertyValues("HeatTransferCoefficientType"))
            .filter(value -> value.toLowerCase(Locale.ROOT).contains("user")).findFirst().orElseThrow();
        ht.feature("hf1").set("HeatTransferCoefficientType", hUser);
        ht.feature("hf1").set("h", "h_air+h_rad");
        ht.feature("hf1").selection().named("sel4");
        ht.feature("tc1").label("Friction heating and partition, one rubbing face");
        ht.feature("tc1").set("Pb", "P_brake(t)/2");
        ht.feature("tc1").set("ContactModel", "EquThinLayer");
        ht.feature("tc1").set("Req", "1/h_contact");
        ht.feature("sar1").active(false);
        ht.feature("sar2").active(false);
        ht.feature("ge1").setIndex("equation", "W_disst+intop2(ht.q0)", 1, 0);
        ht.feature("ge1").label("Integrated generated and dissipated heat, half rotor");
        ht.feature("init1").set("Tinit", "T_air");

        for (String plot : new String[]{"pg3"}) {
            m.result().remove(plot);
        }
        m.result().dataset().remove("par1");
        m.result().dataset().remove("cln1");
        c.func().remove("an1");
        c.func().remove("pw1");
        for (String p : new String[]{"mu", "v0", "a0", "r_wheel", "m_car", "t_brake_start", "t_brake_end"}) {
            m.param().remove(p);
        }
        m.result("pg1").label("3D temperature | disc and pad");
        m.result("pg2").label("Energy traces | generated and lost (log scale, tutorial)");
        m.result("pg4").label("Interface temperature | disc and pad");

        c.mesh("mesh1").feature("size").set("hauto", 4);
        c.mesh("mesh1").feature("swe1").feature("dis1").set("numelem", 4);
        c.mesh("mesh1").run();
        var study = m.study("std1");
        study.label("Test2 | pedal input to standstill");
        var time = study.feature("time");
        time.set("tlist", outputTimes);
        time.set("usertol", true);
        time.set("rtol", 0.001);
        var solver = m.sol("sol1");
        solver.clearSolutionData();
        solver.feature("t1").set("tlist", outputTimes);
        solver.feature("t1").set("rtol", 0.001);
        solver.feature("t1").set("maxstepconstraintbdf", "const");
        solver.feature("t1").set("maxstepbdf", "dt_max");
        if (solver.feature("t1").feature().hasTag("fc1")) {
            solver.feature("t1").feature("fc1").set("jtech", "minimal");
        }
        System.out.println("RUN " + system + " t_stop=" + stop);
        solver.runAll();
        System.out.println("SOLVED " + system);

        saveResults(m, system, work);
    }

    private static String filename(String system) {
        return "Test2_FL_" + system + "_Thermal.mph";
    }

    static void saveResults(Model m, String system, Path work) throws Exception {
        String filename = filename(system);
        var c = m.component("comp1");
        for (String tag : new String[]{"max_disc", "max_pad", "avg_disc", "avg_pad", "int_disc", "int_pad"}) {
            if (c.cpl().hasTag(tag)) {
                c.cpl().remove(tag);
            }
        }
        if (m.result().numerical().hasTag("readout")) {
            m.result().numerical().remove("readout");
        }
        m.result().numerical().create("readout", "EvalGlobal");
        var readout = m.result().numerical("readout");
        readout.label("Test2 | prescribed loads and integrated energy");
        readout.set("data", "dset1");
        readout.set("expr", new String[]{"t", "P_brake(t)", "F_pad(t)", "omega_w(t)",
            "2*comp1.W_prod", "2*comp1.W_diss"});
        readout.set("unit", new String[]{"s", "W", "N", "rad/s", "J", "J"});
        double[][] scalar = readout.getReal();

        int[] disc = {1, 2};
        int[] pad = {3};
        double[] maxDisc = fieldSeries(m, "maxDisc", "MaxVolume", disc, "T-T_air", "K");
        double[] maxPad = fieldSeries(m, "maxPad", "MaxVolume", pad, "T-T_air", "K");
        double[] avgDisc = fieldSeries(m, "avgDisc", "AvVolume", disc, "T-T_air", "K");
        double[] avgPad = fieldSeries(m, "avgPad", "AvVolume", pad, "T-T_air", "K");
        double[] storedDisc = fieldSeries(m, "storedDisc", "IntVolume", disc,
            "7870[kg/m^3]*449[J/(kg*K)]*(T-T_air)", "J");
        double[] storedPad = fieldSeries(m, "storedPad", "IntVolume", pad,
            "2000[kg/m^3]*935[J/(kg*K)]*(T-T_air)", "J");
        double[] area = fieldSeries(m, "padArea", "IntSurface", new int[]{11}, "1", "m^2");

        String[] names = {"time_s", "power_both_W", "clamp_N", "omega_radps", "disc_max_rise_K",
            "pad_max_rise_K", "disc_avg_rise_K", "pad_avg_rise_K", "energy_input_J",
            "energy_exterior_J", "energy_stored_J", "one_face_area_m2"};
        double[][] rows = new double[scalar[0].length][names.length];
        int peak = 0;
        for (int i = 0; i < rows.length; i++) {
            rows[i] = new double[]{scalar[0][i], scalar[1][i], scalar[2][i], scalar[3][i],
                maxDisc[i], maxPad[i], avgDisc[i], avgPad[i], scalar[4][i], scalar[5][i],
                2*(storedDisc[i] + storedPad[i]), area[i]};
            if (maxDisc[i] > maxDisc[peak]) {
                peak = i;
            }
        }
        m.result("pg1").setIndex("looplevel", peak + 1, 0);
        m.result("pg4").setIndex("looplevel", peak + 1, 0);
        m.result().table().create("tblReadout", "Table");
        var table = m.result().table("tblReadout");
        table.label("Test2 thermal history");
        table.setColumnHeaders(names);
        table.setTableData(rows);
        m.save(work.resolve(filename).toString());
        table.save(work.resolve(system + "_FL_thermal.txt").toString());
        System.out.printf(Locale.ROOT, "SAVED %s peak rotor rise %.6f K at %.4f s.%n",
            system, maxDisc[peak], scalar[0][peak]);
        ModelUtil.remove("Test2_" + system);
    }

}
