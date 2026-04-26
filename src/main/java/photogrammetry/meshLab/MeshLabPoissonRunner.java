package photogrammetry.meshLab;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;

public class MeshLabPoissonRunner {

    public static void runPoisson(Path meshlabServerExe,
                                  Path inputPly,
                                  Path scriptMlx,
                                  Path outputObj) throws IOException, InterruptedException {

        List<String> cmd = List.of(
                meshlabServerExe.toString(),
                "-i", inputPly.toString(),
                "-o", outputObj.toString(),
                "-s", scriptMlx.toString()
        );

        ProcessBuilder pb = new ProcessBuilder(cmd);
        pb.inheritIO();

        Process p = pb.start();
        int code = p.waitFor();

        if (code != 0) {
            throw new RuntimeException("MeshLabServer failed with exit code: " + code);
        }
    }
}