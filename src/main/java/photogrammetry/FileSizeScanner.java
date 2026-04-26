package photogrammetry;

import java.io.IOException;
import java.nio.file.*;
import java.nio.file.attribute.BasicFileAttributes;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

public class FileSizeScanner {

    private static class FileInfo {
        private final Path path;
        private final long size;

        public FileInfo(Path path, long size) {
            this.path = path;
            this.size = size;
        }

        public Path getPath() {
            return path;
        }

        public long getSize() {
            return size;
        }
    }

    public static void main(String[] args) {


        Path root = Paths.get("C:\\");

        if (!Files.exists(root)) {
            System.out.println("Error: path does not exist: " + root);
            return;
        }

        if (!Files.isDirectory(root)) {
            System.out.println("Error: path is not a directory: " + root);
            return;
        }

        List<FileInfo> files = new ArrayList<>();

        try {
            Files.walkFileTree(root, new SimpleFileVisitor<Path>() {

                @Override
                public FileVisitResult visitFile(Path file, BasicFileAttributes attrs) {
                    if (attrs.isRegularFile()) {
                        files.add(new FileInfo(file, attrs.size()));
                    }
                    return FileVisitResult.CONTINUE;
                }

                @Override
                public FileVisitResult visitFileFailed(Path file, IOException exc) {
                    System.err.println("Skipped inaccessible file/folder: " + file);
                    return FileVisitResult.CONTINUE;
                }

                @Override
                public FileVisitResult preVisitDirectory(Path dir, BasicFileAttributes attrs) {
                    return FileVisitResult.CONTINUE;
                }
            });
        } catch (IOException e) {
            System.err.println("Error while scanning folder: " + e.getMessage());
            return;
        }

        files.sort(Comparator.comparingLong(FileInfo::getSize).reversed());

        if (files.isEmpty()) {
            System.out.println("No files found.");
            return;
        }

        System.out.println("Files sorted from largest to smallest:\n");

        int index = 1;
        for (FileInfo file : files) {
            if(index>100){
                return;
            }
            System.out.printf("%4d. %12s  %s%n",
                    index++,
                    humanReadableSize(file.getSize()),
                    file.getPath().toAbsolutePath());
        }
    }

    private static String humanReadableSize(long bytes) {
        if (bytes < 1024) {
            return bytes + " B";
        }

        double value = bytes;
        String[] units = {"KB", "MB", "GB", "TB"};
        int unitIndex = -1;

        while (value >= 1024 && unitIndex < units.length - 1) {
            value /= 1024;
            unitIndex++;
        }

        return String.format("%.2f %s", value, units[unitIndex]);
    }
}