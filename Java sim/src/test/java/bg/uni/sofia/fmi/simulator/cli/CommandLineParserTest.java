package bg.uni.sofia.fmi.simulator.cli;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.fail;

public class CommandLineParserTest {
    @Test
    public void experimentDefaultsToOutputsDirectory() {
        CommandLineOptions options = CommandLineParser.parse(new String[]{"-e"});
        assertEquals(ExecutionMode.EXPERIMENT, options.executionMode());
        assertEquals("outputs", options.outputDirectory());
        assertEquals("configs/experiments/fleet_study_encounter.yaml", options.configPath());
        assertFalse(options.visualization());
    }

    @Test
    public void experimentAcceptsShortOutputDirectoryOption() {
        CommandLineOptions options = CommandLineParser.parse(new String[]{
                "-e", "-o", "outputs/custom", "configs/experiments/illustrative.yaml"
        });
        assertEquals(ExecutionMode.EXPERIMENT, options.executionMode());
        assertEquals("outputs/custom", options.outputDirectory());
        assertEquals("configs/experiments/illustrative.yaml", options.configPath());
    }

    @Test
    public void experimentAcceptsLongOutputDirectoryOptionAndAssignment() {
        CommandLineOptions space = CommandLineParser.parse(new String[]{"-e", "--output", "Results/Batch"});
        assertEquals("Results/Batch", space.outputDirectory());

        CommandLineOptions assigned = CommandLineParser.parse(new String[]{"-e", "--output=Results/Batch"});
        assertEquals("Results/Batch", assigned.outputDirectory());
    }

    @Test
    public void rejectsOutputDirectoryInRunMode() {
        try {
            CommandLineParser.parse(new String[]{"-r", "-o", "outputs/custom"});
            fail("Output directory must be experiment-only");
        } catch (IllegalArgumentException expected) {
            assertEquals("Output directory is only supported in experiment mode.", expected.getMessage());
        }
    }

    @Test
    public void rejectsMissingDuplicateAndEmptyOutputDirectory() {
        try {
            CommandLineParser.parse(new String[]{"-e", "-o"});
            fail("Missing output directory must be rejected");
        } catch (IllegalArgumentException expected) {
            assertEquals("Output directory is missing after -o.", expected.getMessage());
        }
        try {
            CommandLineParser.parse(new String[]{"-e", "-o", "a", "--output", "b"});
            fail("Duplicate output directory must be rejected");
        } catch (IllegalArgumentException expected) {
            assertEquals("Only one output directory can be specified.", expected.getMessage());
        }
        try {
            CommandLineParser.parse(new String[]{"-e", "--output="});
            fail("Empty output directory must be rejected");
        } catch (IllegalArgumentException expected) {
            assertEquals("Output directory must not be empty.", expected.getMessage());
        }
    }
}
