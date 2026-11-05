import re


def parse_answer_keys(text: str) -> set[str]:
    """
    Extract answer labels A-D from a model response.

    Supported formats:
        Correct answers:
        A. Yes
        D. No
        The correct answer is A.
        Correct answers: A, D
        The correct option is D.
        Answer(s): B
        - B. No — ✅ Correct
        Answer: B
        Correct Answer: **B. No**
    """
    # Remove thinking block
    clean = re.sub(
        r"<think>.*?</think>",
        "",
        text,
        flags=re.DOTALL,
    )
    clean = clean.replace("**","")
    clean = clean.replace("__","")
    clean = clean.replace("<|im_end|>","")

    # Handle repeated per-question answer:
    per_question = re.findall(
        r"(?im)^[ \t]*Answer[ \t]*:[ \t]*"
        r"([A-D])(?=[.) \t]|$)",
        clean,
    )
    if len(per_question) >= 2:
        return set(per_question)

    # Find all structured answer question
    section = re.search(
        r"(?im)^[ \t]*"
        r"(?:Correct[ \t]+answers?|Answers?|Answer\(s\))"
        r"[ \t]*:[ \t]*(.*?)"
        r"(?=^[ \t]*(?:Explanation|Question[ \t]*\d+)"
        r"[ \t]*:|\Z)",
        clean,
        flags=re.DOTALL,
    )
    if section:
        answers = section.group(1).strip()

        # Format
        keys = re.findall(
            r"(?m)^[ \t]*([A-D])[ \t]*[.)](?=[ \t]|$)",
            answers,
        )
        if keys:
            return set(keys)
        if re.fullmatch(
            r"[A-D](?:[ \t]*[,/&][ \t]*[A-D])*[ \t]*\.?",
            answers,
        ):
            return set(re.findall(f"[A-D]", answers))

    # Handle narrative conclusions:
    # The correct answer is A
    narritive = re.search(
        r"\b(?:the[ \t]+)?correct[ \t]+"
        r"(?:answer|option)[ \t]+is[ \t]*:?[ \t]*"
        r"([A-D])(?=[.) \t]|$)",
        clean,
        flags=re.IGNORECASE,
    )
    if narritive:
        return {narritive.group(1).upper()}

    # Handle marked choices
    marked = re.findall(
        r"(?im)^[ \t]*[-*]?[ \t]*"
        r"([A-D])[.)][ \t]+[^\n]*"
        r"[—–-][ \t]*(?:✅[ \t]*)?Correct\b",
        clean,
    )
    return set(marked)
    
