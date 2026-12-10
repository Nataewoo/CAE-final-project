import com.comsol.model.*;
import com.comsol.model.util.*;

public class BuildWeakCheck {
    public static Model run() {
        Model m = ModelUtil.create("Model");
        m.label("WeakForm_1D_Check.mph");
        m.comments("Stationary 1D conduction benchmark. The heated and convection ends"
            + " have a common analytical solution for the Weak Form PDE and built-in heat models.");
        m.param().set("L", "20[mm]", "Slab thickness");
        m.param().set("k0", "20[W/(m*K)]", "Thermal conductivity");
        m.param().set("h0", "50[W/(m^2*K)]", "External convection coefficient");
        m.param().set("q0", "1000[W/m^2]", "Input flux at x=0");
        m.param().set("Tamb", "293.15[K]", "Ambient air temperature");

        m.component().create("comp1", true);
        var c = m.component("comp1");
        c.geom().create("geom1", 1);
        c.geom("geom1").create("slab", "Interval");
        c.geom("geom1").feature("slab").set("coord", new String[]{"0", "L"});
        c.geom("geom1").run();
        c.mesh().create("mesh1");
        c.mesh("mesh1").autoMeshSize(5);
        c.mesh("mesh1").run();

        c.material().create("mat1", "Common");
        var material = c.material("mat1").propertyGroup("def");
        material.set("thermalconductivity", new String[]{"k0"});
        material.set("density", new String[]{"7800[kg/m^3]"});
        material.set("heatcapacity", new String[]{"450[J/(kg*K)]"});

        c.physics().create("ht", "HeatTransfer", "geom1");
        var ht = c.physics("ht");
        ht.create("heatIn", "HeatFluxBoundary", 0);
        ht.feature("heatIn").label("x = 0 | specified inward heat flux");
        ht.feature("heatIn").selection().set(1);
        ht.feature("heatIn").set("q0_input", "q0");
        ht.create("airEnd", "HeatFluxBoundary", 0);
        ht.feature("airEnd").label("x = L | heat loss to air");
        ht.feature("airEnd").selection().set(2);
        ht.feature("airEnd").set("q0_input", "h0*(Tamb-T)");

        c.physics().create("w", "WeakFormPDE", "geom1");
        var w = c.physics("w");
        w.field("dimensionless").field("Tw");
        w.field("dimensionless").component(new String[]{"Tw"});
        w.prop("Units").set("DependentVariableQuantity", "temperature");
        w.prop("Units").set("SourceTermQuantity", "none");
        w.prop("Units").set("CustomSourceTermUnit", "W/m^3");
        w.feature("wfeq1").label("Conduction term after integration by parts");
        w.feature("wfeq1").setIndex("weak", "-k0*Twx*test(Twx)", 0);
        w.create("weakHeat", "WeakContribution", 0);
        w.feature("weakHeat").label("x = 0 | input flux times test function");
        w.feature("weakHeat").selection().set(1);
        w.feature("weakHeat").set("weakExpression", "q0*test(Tw)");
        w.create("weakAir", "WeakContribution", 0);
        w.feature("weakAir").label("x = L | convection flux times test function");
        w.feature("weakAir").selection().set(2);
        w.feature("weakAir").set("weakExpression", "h0*(Tamb-Tw)*test(Tw)");

        c.variable().create("refs");
        c.variable("refs").set("T_exact", "Tamb+q0*(1/h0+(L-x)/k0)", "Analytical temperature");
        c.cpl().create("max1", "Maximum");
        c.cpl("max1").selection().all();

        m.study().create("std1");
        m.study("std1").label("Stationary | 1D verification");
        m.study("std1").create("stat", "Stationary");
        m.study("std1").run();

        m.result().numerical().create("verify", "EvalGlobal");
        var verify = m.result().numerical("verify");
        verify.label("Peak temperatures and errors against analytical solution");
        verify.set("expr", new String[]{"comp1.max1(T)", "comp1.max1(Tw)", "comp1.max1(T_exact)",
            "comp1.max1(abs(T-T_exact))", "comp1.max1(abs(Tw-T_exact))"});
        verify.set("unit", new String[]{"K", "K", "K", "K", "K"});
        var values = verify.getReal();
        for (double[] v : values) {
            System.out.println("BENCHMARK " + v[0]);
        }
        if (values[3][0] > 1e-6 || values[4][0] > 1e-6) {
            throw new IllegalStateException("Temperature solution differs from analytic result.");
        }
        m.result().create("curves", "PlotGroup1D");
        m.result("curves").label("Analytical, built-in Heat Transfer and Weak Form PDE");
        String[] fields = {"T", "Tw", "T_exact"};
        for (int i = 0; i < fields.length; i++) {
            String tag = "line" + i;
            m.result("curves").feature().create(tag, "LineGraph");
            var graph = m.result("curves").feature(tag);
            graph.selection().set(1);
            graph.set("expr", fields[i]);
            graph.set("unit", "degC");
            graph.set("legend", true);
        }
        return m;
    }

    public static void main(String[] args) {
        run();
    }
}
