package photogrammetry.process;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.List;

public class CommandRunner {

    public static void run(List<String> command, File workingDir) throws IOException, InterruptedException {
        ProcessBuilder pb = new ProcessBuilder(command);
        pb.directory(workingDir);
        pb.redirectErrorStream(true);

        Process process = pb.start();

        StringBuilder output = new StringBuilder();

        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(process.getInputStream(), StandardCharsets.UTF_8))) {
            String line;
            while ((line = reader.readLine()) != null) {
                System.out.println(line);
                output.append(line).append(System.lineSeparator());
            }
        }

        int exitCode = process.waitFor();
        if (exitCode != 0) {
            throw new RuntimeException(
                    "Команда завершилась с ошибкой: " + command + System.lineSeparator() +
                            "----- OpenMVS output -----" + System.lineSeparator() +
                            output
            );
        }
    }
}