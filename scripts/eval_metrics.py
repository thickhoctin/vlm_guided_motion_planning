import re


def parse_answer_keys(text: str) -> set[str]:
    """
    Extract answer labels A-D from a model response.

    Supported formats:
        Correct answers:
        A. Yes
        D. No

        Correct answers: A, D

        Answer(s): B
    """

    match = re.search(
        r"(?:Correct answers?|Answer\(s\))\s*:\s*"
        r"(.*?)(?=\n\s*Explanation\s*:|\Z)",
        text,
        flags=re.IGNORECASE | re.DOTALL,
    )

    if match is None:
        return set()

    answer_section = match.group(1).strip()

    # Case 1: One answer per line, e.g. "A. Yes".
    line_keys = re.findall(
        r"(?m)^\s*([A-D])\s*[\.\)]",
        answer_section,
    )

    if line_keys:
        return set(line_keys)

    # Case 2: Compact format, e.g. "A, D" or "B".
    if re.fullmatch(
        r"[A-D](?:\s*[,/&]\s*[A-D])*\s*\.?",
        answer_section,
    ):
        return set(re.findall(r"[A-D]", answer_section))

    return set()