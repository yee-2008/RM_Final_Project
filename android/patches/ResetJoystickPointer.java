import com.android.tools.smali.dexlib2.DexFileFactory;
import com.android.tools.smali.dexlib2.Opcode;
import com.android.tools.smali.dexlib2.builder.MutableMethodImplementation;
import com.android.tools.smali.dexlib2.builder.instruction.BuilderInstruction11n;
import com.android.tools.smali.dexlib2.builder.instruction.BuilderInstruction22c;
import com.android.tools.smali.dexlib2.iface.Method;
import com.android.tools.smali.dexlib2.immutable.ImmutableMethod;
import com.android.tools.smali.dexlib2.immutable.reference.ImmutableFieldReference;
import com.android.tools.smali.dexlib2.rewriter.DexRewriter;
import com.android.tools.smali.dexlib2.rewriter.Rewriter;
import com.android.tools.smali.dexlib2.rewriter.RewriterModule;
import com.android.tools.smali.dexlib2.rewriter.Rewriters;

/** Patch the selected C1 6.0 APK supplied as a binary. */
public final class ResetJoystickPointer {
    private static final String STICK = "Lcn/hit/c1/joystick/JoystickView;";

    private static Method patch(Method method) {
        if (!method.getDefiningClass().equals(STICK) || !method.getName().equals("reset") ||
                !method.getParameters().isEmpty() || !method.getReturnType().equals("V")) {
            return method;
        }
        var code = new MutableMethodImplementation(method.getImplementation());
        if (code.getRegisterCount() != 2 || code.getInstructions().size() != 4 ||
                code.getInstructions().get(1).getOpcode() != Opcode.IPUT_BOOLEAN) {
            throw new IllegalArgumentException("Unexpected JoystickView.reset implementation");
        }
        // Match the ACTION_UP path. ACTION_MOVE ignores the gesture until a new DOWN.
        code.addInstruction(0, new BuilderInstruction11n(Opcode.CONST_4, 0, -1));
        code.addInstruction(1, new BuilderInstruction22c(Opcode.IPUT, 0, 1,
                new ImmutableFieldReference(STICK, "activePointer", "I")));
        return new ImmutableMethod(method.getDefiningClass(), method.getName(),
                method.getParameters(), method.getReturnType(), method.getAccessFlags(),
                method.getAnnotations(), method.getHiddenApiRestrictions(), code);
    }

    public static void main(String[] args) throws Exception {
        if (args.length != 2) throw new IllegalArgumentException("Usage: input.dex output.dex");
        var input = DexFileFactory.loadDexFile(args[0], null);
        var stick = input.getClasses().stream().filter(c -> c.getType().equals(STICK))
                .findFirst().orElseThrow();
        boolean hasPointer = false;
        for (var field : stick.getFields()) {
            hasPointer |= field.getName().equals("activePointer") && field.getType().equals("I");
        }
        int resetCount = 0;
        for (var method : stick.getMethods()) {
            if (patch(method) != method) ++resetCount;
        }
        if (!hasPointer || resetCount != 1) throw new IllegalArgumentException("Unexpected C1 joystick DEX");
        var rewriter = new DexRewriter(new RewriterModule() {
            @Override public Rewriter<Method> getMethodRewriter(Rewriters rewriters) {
                return ResetJoystickPointer::patch;
            }
        });
        DexFileFactory.writeDexFile(args[1], rewriter.getDexFileRewriter().rewrite(input));
    }
}
